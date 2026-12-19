/*
 * jitter_linux.c — R5F firmware'i ile adil karşılaştırma için Linux tarafı ölçümü.
 *
 * MCU R5F'teki ornek_gorev ile aynı işi Linux kullanıcı alanında yapar: ICM-20948'i
 * spidev üzerinden 1 kHz'de okur (icm20948_get_agmt), mutlak zamanlı uyku
 * (clock_nanosleep TIMER_ABSTIME) ile döner ve örnek aralığının sapmasını ölçer.
 * Çıktı her saniye: aralık min/max, en büyük sapma, >50 us ve >500 us sapma sayısı.
 *
 *   gcc -O2 -o jitter_linux jitter_linux.c icm20948.c -lm
 *   sudo ./jitter_linux [--sure 10] [--rt]      (--rt: SCHED_FIFO 80, en iyi Linux durumu)
 */
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "icm20948.h"

static uint64_t simdi_us(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000ULL + (uint64_t)t.tv_nsec / 1000ULL;
}

int main(int argc, char** argv)
{
    int sure = 10, rt = 0;
    for (int i = 1; i < argc; i++)
    {
        if (strcmp(argv[i], "--sure") == 0 && i + 1 < argc)
            sure = atoi(argv[++i]);
        else if (strcmp(argv[i], "--rt") == 0)
            rt = 1;
    }
    if (rt)
    {
        struct sched_param p = {.sched_priority = 80};
        if (sched_setscheduler(0, SCHED_FIFO, &p) != 0)
            perror("SCHED_FIFO");
    }

    static icm20948_data_t veri;
    static char etiket[] = "icm20948";
    icm20948_handle_t imu = icm20948_create(&veri, etiket);
    icm20948_config_t ayar;
    icm20948_config_default(&ayar);
    ayar.sample_rate_div = 0;
    ayar.enable_mag = false;
    if (imu == NULL || icm20948_spi_bus_init(imu, "/dev/spidev0.3") != 0 || icm20948_configure(imu, &ayar) != 0)
    {
        fprintf(stderr, "ICM-20948 açılamadı\n");
        return 1;
    }

    uint64_t toplam = 0, top50 = 0, top500 = 0, genel_max = 0;
    struct timespec hedef;
    clock_gettime(CLOCK_MONOTONIC, &hedef);
    uint64_t onceki = simdi_us();
    for (int s = 0; s < sure; s++)
    {
        uint64_t pmin = UINT64_MAX, pmax = 0, smax = 0, n50 = 0, n500 = 0, n = 0;
        uint64_t spi_top = 0;
        for (int k = 0; k < 1000; k++)
        {
            hedef.tv_nsec += 1000000L;
            if (hedef.tv_nsec >= 1000000000L)
            {
                hedef.tv_nsec -= 1000000000L;
                hedef.tv_sec++;
            }
            clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &hedef, NULL);
            const uint64_t t0 = simdi_us();
            (void)icm20948_get_agmt(imu);
            spi_top += simdi_us() - t0;
            const uint64_t a = t0 - onceki;
            onceki = t0;
            if (s == 0 && k == 0)
                continue;
            const uint64_t sp = a > 1000 ? a - 1000 : 1000 - a;
            if (a < pmin) pmin = a;
            if (a > pmax) pmax = a;
            if (sp > smax) smax = sp;
            if (sp > 50) n50++;
            if (sp > 500) n500++;
            n++;
        }
        toplam += n;
        top50 += n50;
        top500 += n500;
        if (smax > genel_max) genel_max = smax;
        printf("Linux%s aralik %llu..%llu us, sapma max %llu us, >50us %llu, >500us %llu / %llu | SPI %llu us\n",
               rt ? "(FIFO)" : "", (unsigned long long)pmin, (unsigned long long)pmax, (unsigned long long)smax,
               (unsigned long long)n50, (unsigned long long)n500, (unsigned long long)n,
               (unsigned long long)(spi_top / 1000));
        fflush(stdout);
    }
    printf("OZET Linux%s: %llu ornek, sapma max %llu us, >50us %%%.2f, >500us %%%.3f\n", rt ? "(FIFO)" : "",
           (unsigned long long)toplam, (unsigned long long)genel_max, 100.0 * top50 / toplam,
           100.0 * top500 / toplam);
    icm20948_delete(imu);
    return 0;
}
