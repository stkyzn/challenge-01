"""Kroki hafızası: dünya çerçevesinde log-odds occupancy grid (docs/KROKI_TALIMATLAR.md bölüm 6).

Her karenin yerel kuş bakışı gridi (geometry.KusBakisi.izdusum: 0 bilinmiyor, 1 boş, 2 dolu) robot pozuyla
(x, y, yaw; odometry.ZeminOdometri ya da TUM groundtruth) ortak gride işlenir:
  ℓ ← clip(ℓ + ℓ_ölçüm, ℓ_min, ℓ_max);  boş −0,4, dolu +0,85; gözlenmeyen hücre ℓ = 0 (bilinmiyor) kalır.
Dünya gridi: hücre s (m), merkez (0, 0) = robotun ilk konumu; satır ↑ = +y değil, görüntü düzeni:
  sütun = (x - x0) / s, satır = (y0 - y) / s   (x sağa, y yukarı çizilir).
"""
import math

import numpy as np

from kroki.geometry import BOS, DOLU


class Kroki:
    def __init__(self, boyut_m=20.0, hucre=0.05, l_bos=-0.4, l_dolu=0.85, l_min=-4.0, l_max=4.0, menzil=4.0):
        self.s = hucre
        self.n = int(round(boyut_m / hucre))
        self.x0 = self.y0 = boyut_m / 2              # dünya (0,0) gridin ortasında
        self.L = np.zeros((self.n, self.n), np.float32)
        self.l_bos, self.l_dolu, self.l_min, self.l_max = l_bos, l_dolu, l_min, l_max
        self.menzil = menzil                          # yerelde bundan uzak boş hücreler işlenmez

    def geometri(self):
        """Log-odds dizisi olmadan kopya (hücre/çevrim için yeterli; pano sürecine ucuz gönderim)."""
        g = Kroki.__new__(Kroki)
        g.__dict__.update(self.__dict__)
        g.L = None
        return g

    def dunyadan(self, xy):
        """(N, 2) metre → (satır, sütun) tamsayı ve grid içinde mi maskesi."""
        xy = np.asarray(xy, np.float64).reshape(-1, 2)
        c = np.floor((xy[:, 0] + self.x0) / self.s).astype(int)
        r = np.floor((self.y0 - xy[:, 1]) / self.s).astype(int)
        ok = (r >= 0) & (r < self.n) & (c >= 0) & (c < self.n)
        return r, c, ok

    def hucre_merkezi(self, r, c):
        return np.c_[(np.asarray(c) + 0.5) * self.s - self.x0, self.y0 - (np.asarray(r) + 0.5) * self.s]

    def isle(self, yerel, kb, poz):
        """yerel: KusBakisi.izdusum gridi; kb: o KusBakisi (hücre geometrisi); poz: (x, y, yaw)."""
        x, y, yaw = poz
        c, s = math.cos(yaw), math.sin(yaw)
        for kod, l in ((BOS, self.l_bos), (DOLU, self.l_dolu)):
            r, k = np.nonzero(yerel == kod)
            if not len(r):
                continue
            lx = kb.xmax - (r + 0.5) * kb.s          # robot çerçevesi: x ileri, y sol
            ly = kb.ymax - (k + 0.5) * kb.s
            if kod == BOS:
                yakin = lx * lx + ly * ly < self.menzil ** 2
                lx, ly = lx[yakin], ly[yakin]
            wx, wy = x + c * lx - s * ly, y + s * lx + c * ly
            R, C, ok = self.dunyadan(np.c_[wx, wy])
            # aynı dünya hücresine düşen birden çok yerel hücre tek ölçüm sayılır
            idx = np.unique(R[ok] * self.n + C[ok])
            self.L.flat[idx] = np.clip(self.L.flat[idx] + l, self.l_min, self.l_max)

    def siniflar(self, esik=0.5):
        """-1 bilinmiyor, 0 boş, 1 dolu."""
        out = np.full(self.L.shape, -1, np.int8)
        out[self.L < -esik] = 0
        out[self.L > esik] = 1
        return out
