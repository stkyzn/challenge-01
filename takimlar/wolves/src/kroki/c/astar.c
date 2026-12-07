/* KROKİ A* (8 komşulu, güvenlik maliyetli) — planner.py'deki Python sürümüyle aynı algoritma.
 *
 * Kenar maliyeti: uzunluk (1 ya da √2) × (cost[a] + cost[b]) / 2; sezgisel: Öklid (hücre). cost ≥ 1 → optimal.
 * Python'dan ctypes ile çağrılır (ctypes çağrı süresince GIL'i bırakır → arka plan iş parçacığında gerçek paralellik).
 *
 * Derleme: gcc -O2 -shared -fPIC -o libkroki_astar.so astar.c -lm   (araclar/c_derle.sh)
 */
#include <math.h>
#include <stdint.h>
#include <stdlib.h>

typedef struct { float f; int32_t i; } Dugum;

static void yukari(Dugum *h, int k) {
    Dugum x = h[k];
    while (k > 0) {
        int p = (k - 1) >> 1;
        if (h[p].f <= x.f) break;
        h[k] = h[p];
        k = p;
    }
    h[k] = x;
}

static void asagi(Dugum *h, int n, int k) {
    Dugum x = h[k];
    for (;;) {
        int c = 2 * k + 1;
        if (c >= n) break;
        if (c + 1 < n && h[c + 1].f < h[c].f) c++;
        if (x.f <= h[c].f) break;
        h[k] = h[c];
        k = c;
    }
    h[k] = x;
}

/* Dönüş: yol uzunluğu (hücre sayısı, out'a satır*W+sütun olarak başlangıçtan hedefe), yol yoksa -1,
 * out yetmezse -2, bellek yoksa -3. */
int kroki_astar(const float *cost, const uint8_t *yasak, int H, int W,
                int br, int bc, int hr, int hc, int32_t *out, int out_max) {
    const int N = H * W;
    const int DR[8] = {-1, -1, -1, 0, 0, 1, 1, 1};
    const int DC[8] = {-1, 0, 1, -1, 1, -1, 0, 1};
    const float DL[8] = {1.41421356f, 1.f, 1.41421356f, 1.f, 1.f, 1.41421356f, 1.f, 1.41421356f};
    float *g = malloc(sizeof(float) * N);
    int32_t *ata = malloc(sizeof(int32_t) * N);
    uint8_t *kapali = calloc(N, 1);
    int cap = 1 << 16, n = 0;
    Dugum *h = malloc(sizeof(Dugum) * cap);
    int sonuc = -1;
    if (!g || !ata || !kapali || !h) { sonuc = -3; goto son; }
    for (int i = 0; i < N; i++) { g[i] = INFINITY; ata[i] = -1; }
    const int bas = br * W + bc, hedef = hr * W + hc;
    g[bas] = 0.f;
    h[n++] = (Dugum){hypotf((float)(br - hr), (float)(bc - hc)), bas};
    while (n > 0) {
        Dugum d = h[0];
        h[0] = h[--n];
        if (n) asagi(h, n, 0);
        const int i = d.i;
        if (kapali[i]) continue;
        if (i == hedef) {
            int L = 0;
            for (int j = i; j >= 0; j = ata[j]) L++;
            if (L > out_max) { sonuc = -2; goto son; }
            int k = L - 1;
            for (int j = i; j >= 0; j = ata[j]) out[k--] = j;
            sonuc = L;
            goto son;
        }
        kapali[i] = 1;
        const int r = i / W, c = i % W;
        for (int k = 0; k < 8; k++) {
            const int nr = r + DR[k], nc = c + DC[k];
            if (nr < 0 || nr >= H || nc < 0 || nc >= W) continue;
            const int j = nr * W + nc;
            if (yasak[j] || kapali[j]) continue;
            const float yeni = g[i] + DL[k] * 0.5f * (cost[i] + cost[j]);
            if (yeni < g[j]) {
                g[j] = yeni;
                ata[j] = i;
                if (n == cap) {
                    cap *= 2;
                    Dugum *t = realloc(h, sizeof(Dugum) * cap);
                    if (!t) { sonuc = -3; goto son; }
                    h = t;
                }
                h[n] = (Dugum){yeni + hypotf((float)(nr - hr), (float)(nc - hc)), j};
                yukari(h, n++);
            }
        }
    }
son:
    free(g); free(ata); free(kapali); free(h);
    return sonuc;
}
