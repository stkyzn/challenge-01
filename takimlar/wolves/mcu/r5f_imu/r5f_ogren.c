/*
 * r5f_ogren.c — MCU R5F'te çevrimiçi (çalışırken) öğrenme: segmentasyon başlığının uyarlanması.
 *
 * Aynı firmware'de, IMU örnekleme görevinin ALTINDA bir öncelikte koşar (IMU'nun 1 kHz zamanlaması bozulmaz).
 * Model: fark = w · F + b (zemin - engel logit farkı). Başlangıç w0 = eğitilmiş başlık (Linux BASLA ile yollar).
 * Her GUNCELLE'de biriken sahte etiketli örneklerle bir tam-yığın SGD adımı:
 *     p_i = sigmoid(w · x_i + b),  g = (1/n) Σ (p_i - y_i) x_i + bag (w - w0),  w ← w - oran g
 * ardından izdüşüm: |w - w0| > sinir · |w0| ise w, w0 çevresindeki topa geri çekilir (kayma freni).
 * Ayrıca güncellemeden önce, YENİ örneklerde hem w'nin hem w0'ın sahte etiket isabeti ölçülür ve yanıtla gider:
 * öğrenmenin kendini denetlemesi (w, görmediği etiketlerde w0'dan kötüyse Linux SIFIRLA yollayabilir).
 * Benzetimi: araclar/ogrenen/benzet.py (aynı kurallar).
 */
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <kernel/dpl/ClockP.h>
#include <kernel/dpl/DebugP.h>
#include <kernel/dpl/TaskP.h>
#include <drivers/ipc_rpmsg.h>
#include "FreeRTOS.h"
#include "task.h"
#include "r5f_ogren_protokol.h"

static RPMessage_Object gOgrenUc;
static float gW[R5F_OGREN_W_SAYI], gW0[R5F_OGREN_W_SAYI], gGrad[R5F_OGREN_W_SAYI];
static int8_t gQ[R5F_OGREN_TAMPON][R5F_OGREN_OZ];
static float gOlcek[R5F_OGREN_TAMPON];
static uint8_t gY[R5F_OGREN_TAMPON];
static uint32_t gN = 0U, gSurum = 0U, gHazir = 0U;
static float gOran = 0.002f, gBag = 0.01f, gSinir = 0.5f;
static volatile uint32_t *gKapatBayragi = NULL;
static union
{
    r5f_ogren_basla_t basla;
    r5f_ogren_ornek_t ornek;
    r5f_ogren_komut_t komut;
} gGelen;
static r5f_ogren_agirlik_t gGiden;

static float skor(const float *w, uint32_t i)
{
    float s = 0.0f;
    const int8_t *q = gQ[i];
    for (uint32_t j = 0U; j < R5F_OGREN_OZ; j++)
    {
        s += w[j] * (float)q[j];
    }
    return s * gOlcek[i] + w[R5F_OGREN_OZ];
}

static float sigmoid(float s)
{
    if (s > 30.0f) s = 30.0f;
    if (s < -30.0f) s = -30.0f;
    return 1.0f / (1.0f + expf(-s));
}

static float norm_fark(const float *a, const float *b)
{
    float t = 0.0f;
    for (uint32_t j = 0U; j < R5F_OGREN_W_SAYI; j++)
    {
        const float d = a[j] - b[j];
        t += d * d;
    }
    return sqrtf(t);
}

static void sgd(float *isabet_once, float *isabet_w0)
{
    uint32_t dogru = 0U, dogru0 = 0U;
    memset(gGrad, 0, sizeof(gGrad));
    for (uint32_t i = 0U; i < gN; i++)
    {
        const float s = skor(gW, i);
        dogru += ((s > 0.0f) == (gY[i] != 0U)) ? 1U : 0U;
        dogru0 += ((skor(gW0, i) > 0.0f) == (gY[i] != 0U)) ? 1U : 0U;
        const float e = (sigmoid(s) - (float)gY[i]) / (float)gN;
        const float eo = e * gOlcek[i];
        const int8_t *q = gQ[i];
        for (uint32_t j = 0U; j < R5F_OGREN_OZ; j++)
        {
            gGrad[j] += eo * (float)q[j];
        }
        gGrad[R5F_OGREN_OZ] += e;
    }
    for (uint32_t j = 0U; j < R5F_OGREN_W_SAYI; j++)
    {
        gW[j] -= gOran * (gGrad[j] + gBag * (gW[j] - gW0[j]));
    }
    /* izdüşüm: w0 çevresindeki topa */
    float w0n = 0.0f;
    for (uint32_t j = 0U; j < R5F_OGREN_W_SAYI; j++)
    {
        w0n += gW0[j] * gW0[j];
    }
    w0n = sqrtf(w0n);
    const float d = norm_fark(gW, gW0);
    if ((d > gSinir * w0n) && (d > 0.0f))
    {
        const float k = gSinir * w0n / d;
        for (uint32_t j = 0U; j < R5F_OGREN_W_SAYI; j++)
        {
            gW[j] = gW0[j] + k * (gW[j] - gW0[j]);
        }
    }
    *isabet_once = (gN > 0U) ? (float)dogru / (float)gN : 0.0f;
    *isabet_w0 = (gN > 0U) ? (float)dogru0 / (float)gN : 0.0f;
}

static void agirlik_yolla(uint16_t cekirdek, uint32_t uc, uint32_t ornek, uint32_t sgd_us, float io, float i0)
{
    float w0n = 0.0f;
    for (uint32_t j = 0U; j < R5F_OGREN_W_SAYI; j++)
    {
        w0n += gW0[j] * gW0[j];
    }
    const float kayma = (w0n > 0.0f) ? norm_fark(gW, gW0) / sqrtf(w0n) : 0.0f;
    for (uint32_t p = 0U; p < R5F_OGREN_PARCA_SAYI; p++)
    {
        const uint32_t bas = p * R5F_OGREN_PARCA_BOY;
        const uint32_t n = (R5F_OGREN_W_SAYI - bas < R5F_OGREN_PARCA_BOY) ? (R5F_OGREN_W_SAYI - bas) : R5F_OGREN_PARCA_BOY;
        memset(&gGiden, 0, sizeof(gGiden));
        gGiden.sihirli = R5F_OGREN_SIHIRLI;
        gGiden.komut = R5F_OGREN_AGIRLIK;
        gGiden.parca = (uint16_t)p;
        gGiden.surum = gSurum;
        gGiden.n = n;
        gGiden.ornek = ornek;
        gGiden.sgd_us = sgd_us;
        gGiden.kayma = kayma;
        gGiden.isabet_once = io;
        gGiden.isabet_w0 = i0;
        memcpy(gGiden.deger, &gW[bas], n * sizeof(float));
        (void)RPMessage_send(&gGiden, (uint16_t)(offsetof(r5f_ogren_agirlik_t, deger) + n * sizeof(float)), cekirdek, uc,
                             RPMessage_getLocalEndPt(&gOgrenUc), 100U);
    }
}

static void ogren_gorev(void *args)
{
    (void)args;
    portTASK_USES_FLOATING_POINT();   /* FPU bağlamı: IMU görevi (AHRS) araya girince float yazmaçları bozulmasın */
    uint16_t boy, cekirdek;
    uint32_t uc;
    while (*gKapatBayragi == 0U)
    {
        boy = (uint16_t)sizeof(gGelen);
        const int32_t st = RPMessage_recv(&gOgrenUc, &gGelen, &boy, &cekirdek, &uc, SystemP_WAIT_FOREVER);
        if ((*gKapatBayragi != 0U) || (st != SystemP_SUCCESS) || (boy < 8U) || (gGelen.komut.sihirli != R5F_OGREN_SIHIRLI))
        {
            continue;
        }
        switch (gGelen.komut.komut)
        {
            case R5F_OGREN_BASLA:
            {
                const r5f_ogren_basla_t *b = &gGelen.basla;
                const uint32_t bas = (uint32_t)b->parca * R5F_OGREN_PARCA_BOY;
                if ((b->parca < R5F_OGREN_PARCA_SAYI) && (bas + b->n <= R5F_OGREN_W_SAYI) && (b->n <= R5F_OGREN_PARCA_BOY))
                {
                    memcpy(&gW0[bas], b->deger, b->n * sizeof(float));
                    gOran = b->oran; gBag = b->bag; gSinir = b->sinir;
                    if (b->parca == R5F_OGREN_PARCA_SAYI - 1U)
                    {
                        memcpy(gW, gW0, sizeof(gW));
                        gN = 0U; gSurum = 0U; gHazir = 1U;
                        DebugP_log("[KROKI R5F ogren] basladi: oran %d e-4, bag %d e-4, sinir %d e-2\r\n",
                                   (int)(gOran * 1e4f), (int)(gBag * 1e4f), (int)(gSinir * 1e2f));
                        agirlik_yolla(cekirdek, uc, 0U, 0U, 0.0f, 0.0f);
                    }
                }
                break;
            }
            case R5F_OGREN_ORNEK:
                if ((gHazir != 0U) && (gN < R5F_OGREN_TAMPON) && (boy >= (uint16_t)sizeof(r5f_ogren_ornek_t)))
                {
                    memcpy(gQ[gN], gGelen.ornek.q, R5F_OGREN_OZ);
                    gOlcek[gN] = gGelen.ornek.olcek;
                    gY[gN] = (gGelen.ornek.etiket != 0U) ? 1U : 0U;
                    gN++;
                }
                break;
            case R5F_OGREN_GUNCELLE:
                if ((gHazir != 0U) && (gN > 0U))
                {
                    float io, i0;
                    const uint64_t t0 = ClockP_getTimeUsec();
                    sgd(&io, &i0);
                    const uint32_t us = (uint32_t)(ClockP_getTimeUsec() - t0);
                    const uint32_t n = gN;
                    gSurum++;
                    gN = 0U;
                    agirlik_yolla(cekirdek, uc, n, us, io, i0);
                }
                break;
            case R5F_OGREN_SIFIRLA:
                memcpy(gW, gW0, sizeof(gW));
                gN = 0U;
                gSurum++;
                agirlik_yolla(cekirdek, uc, 0U, 0U, 0.0f, 0.0f);
                break;
            default:
                break;
        }
    }
    TaskP_exit();
}

#define OGREN_YIGIN (16U * 1024U)
static uint8_t gOgrenYigin[OGREN_YIGIN] __attribute__((aligned(32)));
static TaskP_Object gOgrenGorev;

void r5f_ogren_baslat(uint32_t oncelik, volatile uint32_t *kapat)
{
    RPMessage_CreateParams cp;
    TaskP_Params p;
    gKapatBayragi = kapat;
    RPMessage_CreateParams_init(&cp);
    cp.localEndPt = R5F_OGREN_UC_NOKTASI;
    DebugP_assert(RPMessage_construct(&gOgrenUc, &cp) == SystemP_SUCCESS);
    DebugP_assert(RPMessage_announce(CSL_CORE_ID_A53SS0_0, R5F_OGREN_UC_NOKTASI, "rpmsg_chrdev") == SystemP_SUCCESS);
    TaskP_Params_init(&p);
    p.name = "kroki_ogren";
    p.stackSize = OGREN_YIGIN;
    p.stack = gOgrenYigin;
    p.priority = oncelik;
    p.taskMain = ogren_gorev;
    p.args = NULL;
    DebugP_assert(TaskP_construct(&gOgrenGorev, &p) == SystemP_SUCCESS);
}

void r5f_ogren_coz(void)
{
    RPMessage_unblock(&gOgrenUc);
}
