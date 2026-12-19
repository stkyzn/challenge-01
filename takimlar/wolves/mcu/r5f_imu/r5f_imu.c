/*
 * KROKİ: MCU R5F'te gerçek zamanlı IMU + AHRS firmware'i (FreeRTOS, MCU+ SDK).
 *
 * T3 Gemstone O1'de Edge AI kurulumu C7x'leri (TIDL, TIOVX) ve main R5F'i (VPAC/DMPAC) TI vision_apps'e verir;
 * MCU R5F boş kalır. Kart IMU'su (ICM-20948) tam bu çekirdeğin alanındaki MCU_MCSPI0'a (CS3) bağlıdır.
 * Bu firmware IMU'yu Linux yerine MCU R5F'te okur:
 *   - örnekleme görevi: 1 kHz, en yüksek öncelik, Linux zamanlayıcısından bağımsız (kart Linux'unda imu-udp 100 Hz idi);
 *     her örnekte Mahony AHRS (imu/ahrs.c, Linux sürümüyle aynı kod) ve aralık sapması ölçümü;
 *   - gönderici görevi: son durumu 100 Hz'de RPMsg ile Linux'a yollar; Linux yavaşlarsa paket düşer, örnekleme sürmez;
 *   - komut görevi: Linux'tan BASLA / DUR / MAG_KAL komutları; remoteproc kapatma isteğinde düzgün kapanış.
 * Diğer çekirdeklerle IPC kapalıdır (example.syscfg): vision_apps'in RTOS IPC belleğine dokunulmaz.
 * Sürücü: imu/icm20948.c (ICM20948_R5F ile derlenir; SPI aktarımı aşağıdaki icm20948_r5f_transfer).
 */
#include <stdint.h>
#include <string.h>
#include <kernel/dpl/ClockP.h>
#include <kernel/dpl/DebugP.h>
#include <kernel/dpl/HwiP.h>
#include <kernel/dpl/SemaphoreP.h>
#include <kernel/dpl/TaskP.h>
#include <drivers/ipc_notify.h>
#include <drivers/ipc_rpmsg.h>
#include <drivers/mcspi.h>
#include <drivers/hw_include/cslr_soc.h>
#include <drivers/hw_include/hw_types.h>
#include "ti_drivers_config.h"
#include "ti_drivers_open_close.h"
#include "ti_board_open_close.h"
#include "FreeRTOS.h"
#include "task.h"

#include "icm20948.h"
#include "ahrs.h"
#include "r5f_imu_protokol.h"

void r5f_ogren_baslat(uint32_t oncelik, volatile uint32_t *kapat);
void r5f_ogren_coz(void);

#define ORNEK_HZ           (1000U)
#define PAKET_BOLEN        (10U)          /* 1 kHz / 10 = 100 Hz paket */
#define JIRO_KAL_ORNEK     (1000)         /* 1 s, kart durgun olmalı */
#define JIRO_KAL_ARALIK_US (1000)
#define DERECE_RAD         (0.01745329252f)

#define ORNEK_ONCELIK      (configMAX_PRIORITIES - 2)
#define GONDER_ONCELIK     (6U)
#define KOMUT_ONCELIK      (7U)
#define YIGIN              (8U * 1024U)

static uint8_t gOrnekYigin[YIGIN] __attribute__((aligned(32)));
static uint8_t gGonderYigin[YIGIN] __attribute__((aligned(32)));
static uint8_t gKomutYigin[YIGIN] __attribute__((aligned(32)));
static TaskP_Object gOrnekGorev, gGonderGorev, gKomutGorev;

static RPMessage_Object gUcNokta;
static SemaphoreP_Object gPaketHazir;    /* örnekleme → gönderici */
static SemaphoreP_Object gOrnekBitti;    /* örnekleme görevi kapanışta çıktı */

static volatile uint32_t gKapat = 0U;
static volatile uint32_t gKapatCekirdek = 0U;

/* Linux aboneliği: komut görevi yazar, gönderici okur */
static volatile uint32_t gAbone = 0U;
static volatile uint16_t gAboneCekirdek = 0U;
static volatile uint32_t gAboneUc = 0U;

/* Manyetometre kalibrasyonu (Linux'tan); varsayılan birim */
static float gMagOfset[3] = {0.0f, 0.0f, 0.0f};
static float gMagOlcek[3] = {1.0f, 1.0f, 1.0f};
static volatile uint32_t gMagKalibre = 0U;

/* Örnekleme ↔ gönderici arasında paylaşılan son paket (kritik bölümle kopyalanır) */
static r5f_imu_paket_t gPaket;
static volatile uint32_t gDusenPaket = 0U;

/* ---------------- SPI aktarımı (icm20948.c bunu çağırır) ---------------- */
static MCSPI_ChConfig gImuKanal;

int icm20948_r5f_transfer(const uint8_t* tx, uint8_t* rx, uint32_t len)
{
    MCSPI_Transaction t;
    MCSPI_Transaction_init(&t);
    t.channel = gImuKanal.chNum;
    t.dataSize = 8U;
    t.csDisable = TRUE;
    t.count = len;
    t.txBuf = (void*)tx;
    t.rxBuf = (void*)rx;
    t.args = NULL;
    const int32_t st = MCSPI_transfer(gMcspiHandle[CONFIG_MCSPI_IMU], &t);
    return ((st == SystemP_SUCCESS) && (t.status == MCSPI_TRANSFER_COMPLETED)) ? 0 : -1;
}

/* ICM-20948 WHO_AM_I (bank 0, 0x00) = 0xEA. D0/D1 yönü kartın DT'sine göre değişebilir: ikisini de dene. */
static int imu_kimlik_oku(void)
{
    uint8_t tx[2] = {0x7FU, 0x00U};   /* REG_BANK_SEL = 0 */
    uint8_t rx[2];
    (void)icm20948_r5f_transfer(tx, rx, 2U);
    tx[0] = 0x80U;                    /* okuma | WHO_AM_I */
    tx[1] = 0x00U;
    if (icm20948_r5f_transfer(tx, rx, 2U) != 0)
    {
        return -1;
    }
    return rx[1];
}

/* Tek yazmaç yaz/oku (bulunulan bank) */
static int yaz1(uint8_t r, uint8_t v)
{
    uint8_t tx[2] = {r, v}, rx[2];
    return icm20948_r5f_transfer(tx, rx, 2U);
}
static int oku1(uint8_t r)
{
    uint8_t tx[2] = {(uint8_t)(r | 0x80U), 0U}, rx[2] = {0U, 0U};
    if (icm20948_r5f_transfer(tx, rx, 2U) != 0) return -1;
    return rx[1];
}
/* Önceki çalıştırmadan kalan durumu temizle: bank 0, yardımcı I2C kapalı, tam sıfırlama */
static void imu_temizle(void)
{
    for (uint8_t b = 0U; b < 4U; b++)
    {
        (void)yaz1(0x7FU, 0x00U);
    }
    (void)yaz1(0x03U, 0x00U);          /* USER_CTRL: I2C_MST_EN kapalı */
    ClockP_usleep(10000U);
    (void)yaz1(0x06U, 0x80U);          /* PWR_MGMT_1: DEVICE_RESET */
    ClockP_usleep(100000U);
    (void)yaz1(0x06U, 0x01U);          /* uyan, otomatik saat */
    ClockP_usleep(20000U);
    (void)yaz1(0x03U, 0x10U);          /* I2C_IF_DIS: yalnız SPI */
    DebugP_log("[KROKI R5F] sensor sifirlandi: WHO=%02x PWR_MGMT_1=%02x\r\n", (unsigned)oku1(0x00U), (unsigned)oku1(0x06U));
}

static int imu_hat_bul(void)
{
    int id;
    /* MCU_SPI0'da başka aygıtlar da var (CS0, CS1 basınç sensörü, CS2). MCSPI_open modülü
     * sıfırlayınca bu kanalların CHCONF.EPOL'ü 0'a (etkin-yüksek) döner: CS'ler boştayken
     * düşük kalır, aygıtlar IMU ile aynı anda seçilir ve MISO hattında çakışır. Linux
     * hepsini etkin-düşük kurar; aynısını yapıp CS0..2'yi boşta yüksek tutuyoruz. */
    for (uint32_t ch = 0U; ch < 3U; ch++)
    {
        const uint32_t adr = (uint32_t)CSL_MCU_MCSPI0_CFG_BASE + 0x12CU + (0x14U * ch);
        HW_WR_REG32(adr, HW_RD_REG32(adr) | (1U << 6));
    }
    ClockP_usleep(1000U);
    gImuKanal = gConfigMcspiImuChCfg[0];
    /* Güvenlik payı: 4 MHz ve 3 çevrim CS boşluğu (6 MHz/0 çevrim ile de çalışıyor; asıl sorun CS EPOL'dü) */
    gImuKanal.bitRate = 4000000U;
    gImuKanal.csIdleTime = MCSPI_TCS0_3_CLK;
    (void)MCSPI_chConfig(gMcspiHandle[CONFIG_MCSPI_IMU], &gImuKanal);
    id = imu_kimlik_oku();
    DebugP_log("[KROKI R5F] WHO_AM_I (D0 cikis, D1 giris) = 0x%02x\r\n", (unsigned)(id & 0xFF));
    if (id == 0xEA)
    {
        return 0;
    }
    gImuKanal.inputSelect = MCSPI_IS_D0;
    gImuKanal.dpe0 = MCSPI_DPE_DISABLE;
    gImuKanal.dpe1 = MCSPI_DPE_ENABLE;
    if (MCSPI_chConfig(gMcspiHandle[CONFIG_MCSPI_IMU], &gImuKanal) != SystemP_SUCCESS)
    {
        return -1;
    }
    id = imu_kimlik_oku();
    DebugP_log("[KROKI R5F] WHO_AM_I (D1 cikis, D0 giris) = 0x%02x\r\n", (unsigned)(id & 0xFF));
    return (id == 0xEA) ? 0 : -1;
}

/* ---------------- örnekleme görevi: 1 kHz ---------------- */
static void ornek_gorev(void* args)
{
    (void)args;
    portTASK_USES_FLOATING_POINT();   /* R5F FreeRTOS: FPU yazmaçları yalnız bunu çağıran görevlerde saklanır */
    static icm20948_data_t veri;
    static char etiket[] = "[KROKI R5F ICM20948]";
    icm20948_handle_t imu = NULL;
    icm20948_config_t ayar;
    ahrs_t ahrs;
    uint32_t durum = 0U, n = 0U, pencere = 0U, spi_hata = 0U, sapma_max = 0U, sapma_50 = 0U;
    uint32_t pmin = 0xFFFFFFFFU, pmax = 0U, spi_us = 0U, ahrs_us = 0U;
    uint64_t onceki = 0U;

    if (imu_hat_bul() != 0)
    {
        DebugP_log("[KROKI R5F] HATA: ICM-20948 yanit vermiyor (Linux SPI surucusu ayrildi mi?)\r\n");
        goto cikis;
    }
    imu_temizle();
    imu = icm20948_create(&veri, etiket);
    icm20948_config_default(&ayar);
    ayar.sample_rate_div = 0U;
   /* ODR 1125 Hz; 1 kHz'de okunur (51 Hz alçak geçiren süzgeç örtüşmeyi önler) */
    if ((imu == NULL) || (icm20948_spi_bus_init(imu, NULL) != 0) || (icm20948_configure(imu, &ayar) != 0))
    {
        DebugP_log("[KROKI R5F] HATA: ICM-20948 yapilandirilamadi\r\n");
        goto cikis;
    }
    /* Manyetometre (yardımcı I2C arkasındaki AK09916) bazen ilk denemede yanıt vermiyor (özellikle firmware
     * yeniden başlatılınca); yardımcı I2C yöneticisini sıfırlayıp yapılandırmayı iki kez daha dene. */
    for (int deneme = 0; (deneme < 2) && !icm20948_mag_available(imu); deneme++)
    {
        DebugP_log("[KROKI R5F] manyetometre yok, yardimci I2C sifirlanip yeniden deneniyor (%d)\r\n", deneme + 1);
        (void)yaz1(0x7FU, 0x00U);
        (void)yaz1(0x03U, 0x12U);      /* USER_CTRL: I2C_IF_DIS | I2C_MST_RST */
        ClockP_usleep(50000U);
        if (icm20948_configure(imu, &ayar) != 0)
        {
            break;
        }
    }
    durum |= R5F_IMU_DURUM_HAZIR;
    if (icm20948_mag_available(imu))
    {
        durum |= R5F_IMU_DURUM_MAG;
    }
    DebugP_log("[KROKI R5F] jiroskop kalibrasyonu (1 s, kart durgun) ...\r\n");
    for (int deneme = 0; deneme < 3; deneme++)   /* tek bir titreşim/gürültü örneği kalibrasyonu düşürmesin */
    {
        if (icm20948_calibrate_gyro(imu, JIRO_KAL_ORNEK, JIRO_KAL_ARALIK_US) == 0)
        {
            durum |= R5F_IMU_DURUM_JIRO_KAL;
            break;
        }
    }
    ahrs_init(&ahrs, AHRS_DEFAULT_KP, AHRS_DEFAULT_KI);
    DebugP_log("[KROKI R5F] ornekleme basladi: %u Hz, durum 0x%x\r\n", ORNEK_HZ, (unsigned)durum);

    /* mutlak tik zamanlaması (FreeRTOS tiki 1 kHz; xTaskDelayUntil bu kütüphanede derlenmemiş) */
    TickType_t sonraki = xTaskGetTickCount() + 1U;
    onceki = ClockP_getTimeUsec();
    while (gKapat == 0U)
    {
        const TickType_t simdi = xTaskGetTickCount();
        if ((int32_t)(sonraki - simdi) > 0)
        {
            vTaskDelay(sonraki - simdi);
        }
        sonraki += pdMS_TO_TICKS(1000U / ORNEK_HZ);
        if ((int32_t)(xTaskGetTickCount() - sonraki) > 0)
        {
            sonraki = xTaskGetTickCount() + 1U;   /* geride kaldıysa yeniden hizala (birikmiş gecikme yok) */
        }

        const uint64_t t0 = ClockP_getTimeUsec();
        const int r = icm20948_get_agmt(imu);
        const uint64_t t1 = ClockP_getTimeUsec();
        spi_us = (uint32_t)(t1 - t0);
        if (r != 0)
        {
            spi_hata++;
            continue;
        }

        const uint32_t aralik = (uint32_t)(t0 - onceki);
        onceki = t0;
        const uint32_t sapma = (aralik > 1000U) ? (aralik - 1000U) : (1000U - aralik);
        if (n > 0U)
        {
            if (sapma > sapma_max) sapma_max = sapma;
            if (sapma > 50U) sapma_50++;
            if (aralik < pmin) pmin = aralik;
            if (aralik > pmax) pmax = aralik;
        }

        float mag[3] = {0.0f, 0.0f, 0.0f};
        if ((durum & R5F_IMU_DURUM_MAG) != 0U)
        {
            mag[0] = (veri.mx - gMagOfset[0]) * gMagOlcek[0];
            mag[1] = (veri.my - gMagOfset[1]) * gMagOlcek[1];
            mag[2] = (veri.mz - gMagOfset[2]) * gMagOlcek[2];
        }
        const float dt = (float)aralik * 1.0e-6f;
        ahrs_update(&ahrs, veri.gx * DERECE_RAD, veri.gy * DERECE_RAD, veri.gz * DERECE_RAD,
                    veri.ax, veri.ay, veri.az, mag[0], mag[1], mag[2], (n == 0U) ? 0.001f : dt);
        ahrs_us = (uint32_t)(ClockP_getTimeUsec() - t1);
        n++;
        pencere++;

        if (pencere >= PAKET_BOLEN)
        {
            const uintptr_t k = HwiP_disable();
            gPaket.sihirli = R5F_IMU_SIHIRLI_PAKET;
            gPaket.surum = R5F_IMU_SURUM;
            gPaket.sira++;
            gPaket.durum = durum | ((gMagKalibre != 0U) ? R5F_IMU_DURUM_MAG_KAL : 0U);
            gPaket.t_us = t0;
            gPaket.q[0] = ahrs.q0; gPaket.q[1] = ahrs.q1; gPaket.q[2] = ahrs.q2; gPaket.q[3] = ahrs.q3;
            gPaket.jiro[0] = veri.gx * DERECE_RAD; gPaket.jiro[1] = veri.gy * DERECE_RAD; gPaket.jiro[2] = veri.gz * DERECE_RAD;
            gPaket.ivme[0] = veri.ax; gPaket.ivme[1] = veri.ay; gPaket.ivme[2] = veri.az;
            gPaket.ornek_sayisi = n;
            gPaket.pencere_ornek = pencere;
            gPaket.periyot_min_us = pmin;
            gPaket.periyot_max_us = pmax;
            gPaket.sapma_max_us = sapma_max;
            gPaket.sapma_50us = sapma_50;
            gPaket.spi_hata = spi_hata;
            gPaket.dusen_paket = gDusenPaket;
            gPaket.spi_us = spi_us;
            gPaket.ahrs_us = ahrs_us;
            HwiP_restore(k);
            pencere = 0U;
            pmin = 0xFFFFFFFFU;
            pmax = 0U;
            SemaphoreP_post(&gPaketHazir);
        }
    }

cikis:
    if (imu != NULL)
    {
        icm20948_delete(imu);
    }
    /* kapanış: yardımcı I2C yöneticisini durdur (AK09916 yarım işlemde kalmasın; bir sonraki açılış temiz başlasın) */
    (void)yaz1(0x7FU, 0x00U);
    (void)yaz1(0x03U, 0x10U);
    SemaphoreP_post(&gOrnekBitti);
    /* hata durumunda da görev biter; firmware kapatma isteğine yanıt vermeyi sürdürür */
    while (gKapat == 0U)
    {
        ClockP_sleep(1U);
    }
    TaskP_exit();
}

/* ---------------- gönderici: 100 Hz paket → Linux ---------------- */
static void gonder_gorev(void* args)
{
    (void)args;
    r5f_imu_paket_t p;
    while (gKapat == 0U)
    {
        if (SemaphoreP_pend(&gPaketHazir, SystemP_WAIT_FOREVER) != SystemP_SUCCESS || gKapat != 0U)
        {
            continue;
        }
        if (gAbone == 0U)
        {
            continue;
        }
        const uintptr_t k = HwiP_disable();
        p = gPaket;
        HwiP_restore(k);
        /* bekleme yok: Linux okumazsa paket düşer, örnekleme etkilenmez */
        if (RPMessage_send(&p, (uint16_t)sizeof(p), gAboneCekirdek, gAboneUc,
                           RPMessage_getLocalEndPt(&gUcNokta), SystemP_NO_WAIT) != SystemP_SUCCESS)
        {
            gDusenPaket++;
        }
    }
    TaskP_exit();
}

/* ---------------- komut görevi + kapanış ---------------- */
static void komut_gorev(void* args)
{
    (void)args;
    r5f_imu_komut_t k;
    uint16_t boy, cekirdek;
    uint32_t uc;

    while (1)
    {
        boy = (uint16_t)sizeof(k);
        memset(&k, 0, sizeof(k));
        const int32_t st = RPMessage_recv(&gUcNokta, &k, &boy, &cekirdek, &uc, SystemP_WAIT_FOREVER);
        if (gKapat != 0U)
        {
            break;
        }
        if ((st != SystemP_SUCCESS) || (boy < 8U) || (k.sihirli != R5F_IMU_SIHIRLI_KOMUT))
        {
            continue;
        }
        if (k.komut == R5F_IMU_KOMUT_BASLA)
        {
            gAboneCekirdek = cekirdek;
            gAboneUc = uc;
            gAbone = 1U;
            DebugP_log("[KROKI R5F] Linux abone oldu (uc %u)\r\n", (unsigned)uc);
        }
        else if (k.komut == R5F_IMU_KOMUT_DUR)
        {
            gAbone = 0U;
        }
        else if ((k.komut == R5F_IMU_KOMUT_MAG_KAL) && (boy >= (uint16_t)sizeof(k)))
        {
            const uintptr_t h = HwiP_disable();
            memcpy(gMagOfset, k.mag_ofset, sizeof(gMagOfset));
            memcpy(gMagOlcek, k.mag_olcek, sizeof(gMagOlcek));
            gMagKalibre = 1U;
            HwiP_restore(h);
            DebugP_log("[KROKI R5F] manyetometre kalibrasyonu alindi\r\n");
        }
    }

    /* remoteproc kapatma: örneklemeyi bitir, SPI'yi bırak, onayla, uyu */
    SemaphoreP_post(&gPaketHazir);
    (void)SemaphoreP_pend(&gOrnekBitti, 100U);
    DebugP_log("[KROKI R5F] kapaniyor\r\n");
    Drivers_close();
    IpcNotify_sendMsg(gKapatCekirdek, IPC_NOTIFY_CLIENT_ID_RP_MBOX, IPC_NOTIFY_RP_MBOX_SHUTDOWN_ACK, 1u);
    HwiP_disable();
    __asm__ __volatile__("wfi" "\n\t" : : : "memory");
    TaskP_exit();
}

static void rp_mbox_geri_cagri(uint16_t cekirdek, uint16_t istemci, uint32_t deger, void* args)
{
    (void)args;
    if ((istemci == IPC_NOTIFY_CLIENT_ID_RP_MBOX) && (deger == IPC_NOTIFY_RP_MBOX_SHUTDOWN))
    {
        gKapatCekirdek = cekirdek;
        gKapat = 1U;
        RPMessage_unblock(&gUcNokta);
        r5f_ogren_coz();
    }
}

static void gorev_olustur(TaskP_Object* g, const char* ad, uint8_t* yigin, uint32_t oncelik, TaskP_FxnMain f)
{
    TaskP_Params p;
    TaskP_Params_init(&p);
    p.name = ad;
    p.stackSize = YIGIN;
    p.stack = yigin;
    p.priority = oncelik;
    p.taskMain = f;
    p.args = NULL;
    DebugP_assert(TaskP_construct(g, &p) == SystemP_SUCCESS);
}

void r5f_imu_main(void* args)
{
    (void)args;
    RPMessage_CreateParams cp;

    Drivers_open();
    Board_driversOpen();
    DebugP_log("[KROKI R5F] IMU firmware'i (%s %s)\r\n", __DATE__, __TIME__);

    DebugP_assert(RPMessage_waitForLinuxReady(SystemP_WAIT_FOREVER) == SystemP_SUCCESS);
    IpcNotify_registerClient(IPC_NOTIFY_CLIENT_ID_RP_MBOX, &rp_mbox_geri_cagri, NULL);

    DebugP_assert(SemaphoreP_constructBinary(&gPaketHazir, 0) == SystemP_SUCCESS);
    DebugP_assert(SemaphoreP_constructBinary(&gOrnekBitti, 0) == SystemP_SUCCESS);
    memset(&gPaket, 0, sizeof(gPaket));

    RPMessage_CreateParams_init(&cp);
    cp.localEndPt = R5F_IMU_UC_NOKTASI;
    DebugP_assert(RPMessage_construct(&gUcNokta, &cp) == SystemP_SUCCESS);
    DebugP_assert(RPMessage_announce(CSL_CORE_ID_A53SS0_0, R5F_IMU_UC_NOKTASI, R5F_IMU_SERVIS) == SystemP_SUCCESS);

    gorev_olustur(&gKomutGorev, "kroki_komut", gKomutYigin, KOMUT_ONCELIK, komut_gorev);
    gorev_olustur(&gGonderGorev, "kroki_gonder", gGonderYigin, GONDER_ONCELIK, gonder_gorev);
    gorev_olustur(&gOrnekGorev, "kroki_ornek", gOrnekYigin, ORNEK_ONCELIK, ornek_gorev);
    r5f_ogren_baslat(2U, &gKapat);   /* çevrimiçi öğrenici: en düşük öncelik, IMU'yu asla geciktirmez */
    /* IpcNotify_syncAll() bilerek yok: diğer çekirdeklerle IPC kapalı (vision_apps). */
}
