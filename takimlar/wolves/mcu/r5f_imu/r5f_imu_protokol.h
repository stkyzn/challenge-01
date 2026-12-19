/*
 * KROKİ: MCU R5F IMU firmware'i ile Linux köprüsü (imu/r5f_kopru.c) arasındaki RPMsg mesajları.
 * Her iki tarafta da aynı dosya kullanılır; alanlar 4 bayt hizalı, küçük-endian (R5F ve A53 aynı).
 */
#ifndef R5F_IMU_PROTOKOL_H
#define R5F_IMU_PROTOKOL_H

#include <stdint.h>

#define R5F_IMU_SERVIS      "rpmsg_chrdev"   /* Linux'ta rpmsg_char sürücüsünün bağlandığı servis adı */
#define R5F_IMU_UC_NOKTASI  (14U)            /* firmware'in dinlediği RPMsg uç noktası */

#define R5F_IMU_SIHIRLI_KOMUT  (0x4B4D4F4BU)  /* "KOMK" */
#define R5F_IMU_SIHIRLI_PAKET  (0x4B4F524BU)  /* "KROK" */
#define R5F_IMU_SURUM          (1U)

/* Linux → R5F */
enum
{
    R5F_IMU_KOMUT_BASLA = 1,   /* gönderen uç noktaya 100 Hz paket akışı başlat */
    R5F_IMU_KOMUT_DUR = 2,     /* akışı durdur (örnekleme sürer) */
    R5F_IMU_KOMUT_MAG_KAL = 3, /* manyetometre kalibrasyonunu ayarla (imu_mag_cal.conf'tan) */
};

typedef struct
{
    uint32_t sihirli;      /* R5F_IMU_SIHIRLI_KOMUT */
    uint32_t komut;        /* R5F_IMU_KOMUT_* */
    float mag_ofset[3];    /* uT, sert demir */
    float mag_olcek[3];    /* yumuşak demir köşegen ölçeği */
} r5f_imu_komut_t;

/* R5F → Linux, 100 Hz */
typedef struct
{
    uint32_t sihirli;        /* R5F_IMU_SIHIRLI_PAKET */
    uint32_t surum;          /* R5F_IMU_SURUM */
    uint32_t sira;           /* paket sıra numarası (kayıp paket tespiti) */
    uint32_t durum;          /* bit0 IMU hazır, bit1 manyetometre var, bit2 manyetometre kalibre, bit3 jiroskop kalibre */
    uint64_t t_us;           /* son örneğin R5F saatindeki anı, mikrosaniye */
    float q[4];              /* AHRS dördeyi (w, x, y, z), gövde → dünya (NWU) */
    float jiro[3];           /* rad/s, sapma düzeltilmiş, son örnek */
    float ivme[3];           /* g, son örnek */
    uint32_t ornek_sayisi;   /* açılıştan beri toplam IMU örneği (1 kHz) */
    uint32_t pencere_ornek;  /* bu paketin kapsadığı örnek sayısı (normalde 10) */
    uint32_t periyot_min_us; /* bu penceredeki en kısa örnekleme aralığı */
    uint32_t periyot_max_us; /* bu penceredeki en uzun örnekleme aralığı */
    uint32_t sapma_max_us;   /* açılıştan beri |aralık − 1000 µs| en büyüğü */
    uint32_t sapma_50us;     /* açılıştan beri sapması 50 µs'yi aşan örnek sayısı */
    uint32_t spi_hata;       /* açılıştan beri başarısız SPI okuması */
    uint32_t dusen_paket;    /* Linux'a gönderilemeyen paket (arabellek dolu) */
    uint32_t spi_us;         /* son IMU okumasının SPI süresi */
    uint32_t ahrs_us;        /* son AHRS güncellemesinin süresi */
} r5f_imu_paket_t;

#define R5F_IMU_DURUM_HAZIR      (1U << 0)
#define R5F_IMU_DURUM_MAG        (1U << 1)
#define R5F_IMU_DURUM_MAG_KAL    (1U << 2)
#define R5F_IMU_DURUM_JIRO_KAL   (1U << 3)

#endif
