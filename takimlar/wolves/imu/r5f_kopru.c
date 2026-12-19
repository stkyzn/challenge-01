// KROKİ: MCU R5F IMU firmware'i (mcu/r5f_imu) → Linux köprüsü.
//
// R5F, IMU'yu 1 kHz'de okuyup AHRS'yi kendisi çalıştırır ve 100 Hz'de RPMsg paketi yollar. Bu program paketleri
// /dev/rpmsgN'den okur ve imu-udp ile AYNI biçimde ("w x y z ...\n") 127.0.0.1:5005'e UDP olarak verir; böylece
// kroki.app (--imu kart) hiç değişmeden çalışır. İstenirse her saniye zamanlama istatistiği basar ve CSV kaydeder.
//
//   imu/r5f_kopru [--cihaz /dev/rpmsgN] [--udp HOST] [--port 5005] [--mag-kal imu_mag_cal.conf] [--istat] [--csv dosya]
//                 [--sure SANIYE]
#include "../mcu/r5f_imu/r5f_imu_protokol.h"
#include "mag_cal.h"
#include <arpa/inet.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

static volatile sig_atomic_t g_calisiyor = 1;
static void sinyal(int s)
{
    (void)s;
    g_calisiyor = 0;
}

static double simdi_s(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (double)t.tv_sec + (double)t.tv_nsec * 1e-9;
}

// MCU R5F'in (79000000.r5f) rpmsg_chrdev kanalına (uç 14) bağlı /dev/rpmsgN'i bul.
static int cihaz_bul(char* yol, size_t boy)
{
    DIR* d = opendir("/sys/class/rpmsg");
    if (d == NULL)
    {
        return -1;
    }
    struct dirent* e;
    int bulundu = -1;
    while ((e = readdir(d)) != NULL)
    {
        if (strncmp(e->d_name, "rpmsg", 5) != 0 || strncmp(e->d_name, "rpmsg_ctrl", 10) == 0)
        {
            continue;
        }
        char bag[PATH_MAX], gercek[PATH_MAX];
        snprintf(bag, sizeof(bag), "/sys/class/rpmsg/%s/device", e->d_name);
        if (realpath(bag, gercek) == NULL)
        {
            continue;
        }
        char uc[32];
        snprintf(uc, sizeof(uc), ".rpmsg_chrdev.-1.%u", R5F_IMU_UC_NOKTASI);
        if (strstr(gercek, "79000000.r5f") != NULL && strstr(gercek, uc) != NULL)
        {
            snprintf(yol, boy, "/dev/%s", e->d_name);
            bulundu = 0;
            break;
        }
    }
    closedir(d);
    return bulundu;
}

static void kullanim(const char* ad)
{
    printf("Kullanim: %s [--cihaz /dev/rpmsgN] [--udp HOST] [--port P] [--mag-kal DOSYA] [--istat] [--csv DOSYA] [--sure S]\n", ad);
}

int main(int argc, char** argv)
{
    const char* cihaz = NULL;
    const char* udp_host = "127.0.0.1";
    int udp_port = 5005;
    const char* mag_yol = NULL;
    const char* csv_yol = NULL;
    int istat = 0;
    double sure = 0.0;
    for (int i = 1; i < argc; i++)
    {
        const char* a = argv[i];
        const int sonraki = i + 1 < argc;
        if (!strcmp(a, "--cihaz") && sonraki) cihaz = argv[++i];
        else if (!strcmp(a, "--udp") && sonraki) udp_host = argv[++i];
        else if (!strcmp(a, "--port") && sonraki) udp_port = atoi(argv[++i]);
        else if (!strcmp(a, "--mag-kal") && sonraki) mag_yol = argv[++i];
        else if (!strcmp(a, "--csv") && sonraki) csv_yol = argv[++i];
        else if (!strcmp(a, "--sure") && sonraki) sure = atof(argv[++i]);
        else if (!strcmp(a, "--istat")) istat = 1;
        else { kullanim(argv[0]); return 2; }
    }

    char yol[PATH_MAX];
    if (cihaz == NULL)
    {
        if (cihaz_bul(yol, sizeof(yol)) != 0)
        {
            fprintf(stderr, "MCU R5F rpmsg kanali bulunamadi (firmware yuklu mu? mcu/r5f_imu/yukle.sh)\n");
            return 1;
        }
        cihaz = yol;
    }
    const int fd = open(cihaz, O_RDWR);
    if (fd < 0)
    {
        fprintf(stderr, "%s acilamadi: %s\n", cihaz, strerror(errno));
        return 1;
    }

    signal(SIGINT, sinyal);
    signal(SIGTERM, sinyal);
    signal(SIGHUP, sinyal);

    r5f_imu_komut_t k;
    memset(&k, 0, sizeof(k));
    k.sihirli = R5F_IMU_SIHIRLI_KOMUT;
    if (mag_yol != NULL)
    {
        mag_cal_t cal;
        if (mag_cal_load(&cal, mag_yol) == 0)
        {
            k.komut = R5F_IMU_KOMUT_MAG_KAL;
            memcpy(k.mag_ofset, cal.offset, sizeof(k.mag_ofset));
            memcpy(k.mag_olcek, cal.scale, sizeof(k.mag_olcek));
            if (write(fd, &k, sizeof(k)) != (ssize_t)sizeof(k))
            {
                fprintf(stderr, "kalibrasyon gonderilemedi\n");
            }
        }
        else
        {
            fprintf(stderr, "uyari: %s okunamadi, manyetometre kalibresiz\n", mag_yol);
        }
    }
    k.komut = R5F_IMU_KOMUT_BASLA;
    if (write(fd, &k, sizeof(k)) != (ssize_t)sizeof(k))
    {
        fprintf(stderr, "BASLA gonderilemedi: %s\n", strerror(errno));
        close(fd);
        return 1;
    }

    const int sock = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in hedef;
    memset(&hedef, 0, sizeof(hedef));
    hedef.sin_family = AF_INET;
    hedef.sin_port = htons((uint16_t)udp_port);
    if (sock < 0 || inet_pton(AF_INET, udp_host, &hedef.sin_addr) != 1)
    {
        fprintf(stderr, "UDP hedefi gecersiz: %s\n", udp_host);
        close(fd);
        return 1;
    }

    FILE* csv = NULL;
    if (csv_yol != NULL)
    {
        csv = fopen(csv_yol, "w");
        if (csv != NULL)
        {
            fprintf(csv, "linux_s,sira,t_us,qw,qx,qy,qz,gx,gy,gz,ax,ay,az,ornek,pmin_us,pmax_us,sapma_max_us,sapma50,spi_hata,dusen,spi_us,ahrs_us\n");
        }
    }

    fprintf(stderr, "r5f_kopru: %s -> udp %s:%d\n", cihaz, udp_host, udp_port);
    const double t_bas = simdi_s();
    double t_istat = t_bas, t_onceki = 0.0, linux_aralik_max = 0.0;
    uint32_t sira_onceki = 0, kayip = 0, adet = 0, toplam = 0, pmin = UINT32_MAX, pmax = 0;
    r5f_imu_paket_t p;
    while (g_calisiyor)
    {
        struct pollfd pf = {.fd = fd, .events = POLLIN};
        const int pr = poll(&pf, 1, 500);
        if (pr < 0)
        {
            if (errno == EINTR) continue;
            break;
        }
        if (pr == 0)
        {
            fprintf(stderr, "r5f_kopru: 0,5 s paket yok\n");
            continue;
        }
        const ssize_t n = read(fd, &p, sizeof(p));
        if (n != (ssize_t)sizeof(p) || p.sihirli != R5F_IMU_SIHIRLI_PAKET)
        {
            continue;
        }
        const double t = simdi_s();
        if (toplam > 0)
        {
            if (p.sira != sira_onceki + 1) kayip += p.sira - sira_onceki - 1;
            if (t - t_onceki > linux_aralik_max) linux_aralik_max = t - t_onceki;
        }
        sira_onceki = p.sira;
        t_onceki = t;
        adet++;
        toplam++;
        if (p.periyot_min_us < pmin) pmin = p.periyot_min_us;
        if (p.periyot_max_us > pmax) pmax = p.periyot_max_us;

        char satir[160];
        const int len = snprintf(satir, sizeof(satir), "%.6f %.6f %.6f %.6f %llu\n", (double)p.q[0], (double)p.q[1],
                                 (double)p.q[2], (double)p.q[3], (unsigned long long)p.t_us);
        sendto(sock, satir, (size_t)len, 0, (const struct sockaddr*)&hedef, sizeof(hedef));

        if (csv != NULL)
        {
            fprintf(csv, "%.6f,%u,%llu,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.5f,%.5f,%.5f,%u,%u,%u,%u,%u,%u,%u,%u,%u\n",
                    t - t_bas, p.sira, (unsigned long long)p.t_us, (double)p.q[0], (double)p.q[1], (double)p.q[2],
                    (double)p.q[3], (double)p.jiro[0], (double)p.jiro[1], (double)p.jiro[2], (double)p.ivme[0],
                    (double)p.ivme[1], (double)p.ivme[2], p.ornek_sayisi, p.periyot_min_us, p.periyot_max_us,
                    p.sapma_max_us, p.sapma_50us, p.spi_hata, p.dusen_paket, p.spi_us, p.ahrs_us);
        }
        if (istat && t - t_istat >= 1.0)
        {
            printf("paket %u/s | R5F aralik %u..%u us, sapma max %u us, >50us %u / %u ornek | SPI %u us, AHRS %u us | "
                   "SPI hata %u, R5F'te dusen %u, kayip %u | Linux alis araligi max %.1f ms | durum 0x%x\n",
                   adet, pmin, pmax, p.sapma_max_us, p.sapma_50us, p.ornek_sayisi, p.spi_us, p.ahrs_us, p.spi_hata,
                   p.dusen_paket, kayip, linux_aralik_max * 1e3, p.durum);
            fflush(stdout);
            t_istat = t;
            adet = 0;
            pmin = UINT32_MAX;
            pmax = 0;
            linux_aralik_max = 0.0;
        }
        if (sure > 0.0 && t - t_bas >= sure)
        {
            break;
        }
    }

    k.komut = R5F_IMU_KOMUT_DUR;
    (void)!write(fd, &k, sizeof(k));
    if (csv != NULL) fclose(csv);
    close(sock);
    close(fd);
    return 0;
}
