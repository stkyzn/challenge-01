/*
 * r5f_ogren_protokol.h — MCU R5F çevrimiçi öğrenici ile Linux arasındaki RPMsg iletileri (uç nokta 15).
 *
 * Öğrenilen: segmentasyon modelinin son başlığı, zemin - engel logit farkı: fark = w · F + b (F: 304 özellik).
 * Linux (A53) DOF + düzlem akışı geometrisiyle sahte etiketli hücreleri seçer, özelliklerini (C7x/TIDL çıktısı) int8
 * olarak buraya yollar; R5F SGD ile w'yi günceller ve yeni ağırlığı geri yollar; Linux onu bir sonraki karede C7x'e
 * girdi olarak verir. Bir ileti en çok 496 bayt (Linux vring tamponu 512 - 16 başlık).
 */
#ifndef R5F_OGREN_PROTOKOL_H
#define R5F_OGREN_PROTOKOL_H

#include <stdint.h>

#define R5F_OGREN_UC_NOKTASI   (15U)
#define R5F_OGREN_SIHIRLI      (0x4E52474FU)   /* "OGRN" */
#define R5F_OGREN_OZ           (304U)          /* özellik sayısı */
#define R5F_OGREN_W_SAYI       (R5F_OGREN_OZ + 1U)   /* w + b */
#define R5F_OGREN_PARCA_BOY    (100U)          /* parça başına float */
#define R5F_OGREN_PARCA_SAYI   (4U)            /* 305 = 100 + 100 + 100 + 5 */
#define R5F_OGREN_TAMPON       (256U)          /* bir güncellemede en çok örnek */

enum
{
    R5F_OGREN_BASLA = 1,      /* w0 parçası + hiperparametreler; son parçayla w = w0 */
    R5F_OGREN_ORNEK = 2,      /* bir örnek */
    R5F_OGREN_GUNCELLE = 3,   /* biriken örneklerle bir SGD adımı, ardından AGIRLIK yanıtı */
    R5F_OGREN_SIFIRLA = 4,    /* w = w0 */
    R5F_OGREN_AGIRLIK = 10    /* R5F → Linux */
};

typedef struct
{
    uint32_t sihirli;
    uint16_t komut;           /* R5F_OGREN_BASLA */
    uint16_t parca;           /* 0..3 */
    float oran;               /* öğrenme oranı */
    float bag;                /* w0'a L2 bağ */
    float sinir;              /* |w - w0| <= sinir · |w0| (izdüşüm; kaymayı sınırlar) */
    uint32_t n;               /* bu parçadaki float sayısı */
    float deger[R5F_OGREN_PARCA_BOY];
} r5f_ogren_basla_t;

typedef struct
{
    uint32_t sihirli;
    uint16_t komut;           /* R5F_OGREN_ORNEK */
    uint16_t etiket;          /* 1 zemin, 0 engel */
    float olcek;              /* F_j = q_j * olcek */
    int8_t q[R5F_OGREN_OZ];
} r5f_ogren_ornek_t;

typedef struct
{
    uint32_t sihirli;
    uint16_t komut;           /* GUNCELLE / SIFIRLA */
    uint16_t bos;
} r5f_ogren_komut_t;

typedef struct
{
    uint32_t sihirli;
    uint16_t komut;           /* R5F_OGREN_AGIRLIK */
    uint16_t parca;
    uint32_t surum;           /* güncelleme sayacı */
    uint32_t n;
    uint32_t ornek;           /* bu güncellemedeki örnek sayısı */
    uint32_t sgd_us;          /* SGD süresi (R5F'te ölçülür) */
    float kayma;              /* |w - w0| / |w0| */
    float isabet_once;        /* güncellemeden ÖNCE w'nin bu yeni örneklerdeki sahte etiket isabeti */
    float isabet_w0;          /* aynı örneklerde w0'ın isabeti (öğrenmenin kendini denetlemesi) */
    float deger[R5F_OGREN_PARCA_BOY];
} r5f_ogren_agirlik_t;

#endif
