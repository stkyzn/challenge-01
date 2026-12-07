"""Zemin düzlemi görsel odometrisi: ardışık karelerde ZEMİN piksellerinin hareketi → robotun düzlemde
ilerlemesi (x, y) ve dönüşü (yaw), metre ölçeğinde.

Zincir:
  1. Önceki karede, segmentasyon maskesinin zemin bölgesinde (kenardan aşındırılmış) köşe noktaları.
  2. Optik akış: PC'de OpenCV piramidal Lucas–Kanade (ileri–geri tutarlılık süzgeci).
     Kartta yerine DMPAC-DOF donanımı gelecek (docs/DONANIM.md 2.3); arayüz aynı: (u,v)_{t-1} → (u,v)_t.
  3. Her iki nokta kümesi kendi karesinin IMU eğimiyle zemine izdüşürülür (geometry.KusBakisi.zemine).
     Kamera yüksekliği bilindiği için ölçek gerçektir (tek kameralı görsel odometrinin ölçek belirsizliği yok).
  4. RANSAC ile 2B katı dönüşüm: P_{t-1} = R(dθ) P_t + dt  →  kare t'nin kare t-1'e göre pozu.
  5. Fiziksel süzgeç: adım hızı vmax / açısal hızı wmax'ı aşarsa ya da iç nokta az ise adım reddedilir ve
     son geçerli hız (sabit hız modeli) kullanılır.
  6. Poz birikir: T_t = T_{t-1} · ΔT.
Hareketli engeller maskede "engel" olduğu için akışa girmez.
"""
import math

import cv2
import numpy as np


def katı_2b(a, b, esik=0.03, tekrar=200, rng=None):
    """b → a katı dönüşüm, RANSAC + en küçük kareler (Kabsch 2B). a, b: (N, 2). Dönüş: (θ, t, iç maske) ya da None."""
    rng = rng or np.random.default_rng(0)
    n = len(a)
    if n < 3:
        return None

    def oturt(i):
        ca, cb = a[i].mean(0), b[i].mean(0)
        H = (b[i] - cb).T @ (a[i] - ca)
        th = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
        R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
        return th, ca - R @ cb, R

    # Tüm adaylar tek seferde (kartta A53'te Python döngüsü ~250 ms/kare idi): farklı indeksli rastgele çiftler,
    # 2 noktadan katı dönüşüm, (tekrar, N) artık matrisi; en çok iç noktalı aday (eşitlikte ilki).
    i1 = rng.integers(0, n, tekrar)
    i2 = (i1 + rng.integers(1, n, tekrar)) % n
    A, B = a[np.stack([i1, i2], 1)], b[np.stack([i1, i2], 1)]          # (K, 2, 2)
    ca, cb = A.mean(1), B.mean(1)
    H = np.einsum("kni,knj->kij", B - cb[:, None], A - ca[:, None])
    th = np.arctan2(H[:, 0, 1] - H[:, 1, 0], H[:, 0, 0] + H[:, 1, 1])
    c, s = np.cos(th)[:, None], np.sin(th)[:, None]
    tx = ca[:, :1] - (c * cb[:, :1] - s * cb[:, 1:])
    ty = ca[:, 1:] - (s * cb[:, :1] + c * cb[:, 1:])
    bx, by = b[:, 0][None], b[:, 1][None]
    ic = (a[:, 0][None] - (c * bx - s * by + tx)) ** 2 + (a[:, 1][None] - (s * bx + c * by + ty)) ** 2 < esik * esik
    en_iyi = ic[int(np.argmax(ic.sum(1)))]
    if en_iyi.sum() < 3:
        return None
    th, t, _ = oturt(np.nonzero(en_iyi)[0])
    return th, t, en_iyi


class ZeminOdometri:
    def __init__(self, kusbakisi, en_cok_nokta=300, asindir=7, menzil=4.0, vmax=1.2, wmax=120.0, min_ic=12):
        self.kb = kusbakisi
        self.n = en_cok_nokta
        self.k = np.ones((asindir, asindir), np.uint8)
        self.menzil = menzil          # bundan uzak zemin noktaları kullanılmaz (uzakta eğim hatası büyür)
        self.vmax, self.wmax, self.min_ic = vmax, math.radians(wmax), min_ic
        self.poz = np.array([0.0, 0.0, 0.0])  # x, y, yaw (ilk kare çerçevesinde)
        self.hiz = np.zeros(3)                # son geçerli (vx, vy, w), robot çerçevesinde
        self.onceki = None
        self.reddedilen = 0
        self.son = {}

    def guncelle(self, gri, maske, g, t):
        """gri: (H, W) uint8, maske: 1 zemin, g: aşağı vektörü, t: zaman (sn). Dönüş: poz (x, y, yaw)."""
        if self.onceki is not None:
            dt = max(t - self.onceki[3], 1e-3)
            olc = self._olc(*self.onceki[:3], gri, g)
            if olc is not None and np.linalg.norm(olc[1]) <= self.vmax * dt and abs(olc[0]) <= self.wmax * dt:
                th, tr = olc
                self.hiz = np.array([tr[0] / dt, tr[1] / dt, th / dt])
                self.son["gecerli"] = True
            else:
                self.reddedilen += 1
                th, tr = self.hiz[2] * dt, self.hiz[:2] * dt
            x, y, yaw = self.poz
            c, s = math.cos(yaw), math.sin(yaw)
            self.poz = np.array([x + c * tr[0] - s * tr[1], y + s * tr[0] + c * tr[1], yaw + th])
        self.onceki = (gri, maske, g, t)
        return self.poz.copy()

    def _olc(self, gri0, maske0, g0, gri1, g1):
        """Ham ölçüm: (dθ, dt) ya da None."""
        self.son = {"nokta": 0, "ic": 0, "gecerli": False}
        z = cv2.erode((maske0 == 1).astype(np.uint8), self.k)
        p0 = cv2.goodFeaturesToTrack(gri0, self.n, 0.01, 7, mask=z, blockSize=7)
        if p0 is None or len(p0) < self.min_ic:
            return None
        lk = dict(winSize=(21, 21), maxLevel=3, criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01))
        p1, s1, _ = cv2.calcOpticalFlowPyrLK(gri0, gri1, p0, None, **lk)
        p0r, s2, _ = cv2.calcOpticalFlowPyrLK(gri1, gri0, p1, None, **lk)
        iyi = (s1.ravel() == 1) & (s2.ravel() == 1) & (np.linalg.norm(p0 - p0r, axis=2).ravel() < 0.7)
        a = self.kb.zemine(g0, p0.reshape(-1, 2)[iyi])
        b = self.kb.zemine(g1, p1.reshape(-1, 2)[iyi])
        ok = np.isfinite(a).all(1) & np.isfinite(b).all(1) & (np.linalg.norm(a, axis=1) < self.menzil)
        a, b = a[ok], b[ok]
        self.son["nokta"] = len(a)
        if len(a) < self.min_ic:
            return None
        r = katı_2b(a, b, esik=0.02)
        if r is None:
            return None
        th, t, ic = r
        self.son["ic"] = int(ic.sum())
        if ic.sum() < self.min_ic or ic.mean() < 0.5:
            return None
        return th, t
