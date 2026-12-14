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

Jiroskoplu kip (guncelle(..., dyaw=...), kart IMU'su): dönüş dθ jiroskoptan (AHRS) gelir, görüntüden yalnızca
öteleme kestirilir (tek noktalı RANSAC, oteleme_2b). Görsel adım reddedilse bile dönüş jiroskoptan alınır.
"""
import math
import time
from collections import defaultdict

import cv2
import numpy as np

from kroki.sources import dof as _dof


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


def oteleme_2b(a, b, th, esik=0.02, tekrar=100, rng=None):
    """Dönüşü (th) bilinen b → a ötelemesi: a ≈ R(th) b + t. Tek noktalı RANSAC + iç noktaların ortalaması.
    Dönüş: (th, t, iç maske) ya da None."""
    rng = rng or np.random.default_rng(0)
    n = len(a)
    if n < 3:
        return None
    c, s = math.cos(th), math.sin(th)
    aday = a - b @ np.array([[c, s], [-s, c]])                       # her nokta için t = a - R b
    secim = aday[rng.integers(0, n, min(tekrar, n))]
    ic = ((aday[None] - secim[:, None]) ** 2).sum(2) < esik * esik  # (K, N)
    en_iyi = ic[int(np.argmax(ic.sum(1)))]
    if en_iyi.sum() < 3:
        return None
    return th, aday[en_iyi].mean(0), en_iyi


class ZeminOdometri:
    def __init__(self, kusbakisi, en_cok_nokta=300, asindir=7, menzil=4.0, vmax=1.2, wmax=120.0, min_ic=12,
                 izle=True, yenile_oran=0.8, tespit_aralik=0, dof_adim=10, dof_guven=8, hiz_omru=0.5):
        self.kb = kusbakisi
        self.n = en_cok_nokta
        # izle: önceki adımda izlenen noktalar bir sonraki adımın başlangıcı olur; sayıları son aramada bulunanın
        # yenile_oran katının altına düşünce köşe noktaları yeniden aranır (goodFeaturesToTrack kartta ~19 ms/kare idi;
        # dokusuz zeminde arama n'den az nokta bulduğu için eşik n'ye değil son bulunana göre)
        # ya da son aramadan beri tespit_aralik adım geçince (0 = yalnızca sayıya bak)
        self.izle, self.yenile_oran, self.tespit_aralik = izle, yenile_oran, tespit_aralik
        self._bulunan = 0
        self.izler = None
        self.tespit, self._yas = 0, 0
        self.k = np.ones((asindir, asindir), np.uint8)
        self.menzil = menzil          # bundan uzak zemin noktaları kullanılmaz (uzakta eğim hatası büyür)
        self.vmax, self.wmax, self.min_ic = vmax, math.radians(wmax), min_ic
        self.poz = np.array([0.0, 0.0, 0.0])  # x, y, yaw (ilk kare çerçevesinde)
        self.hiz = np.zeros(3)                # son geçerli (vx, vy, w), robot çerçevesinde
        # sabit hız modeli en çok hiz_omru sn sürer; geçerli ölçüm daha uzun gelmezse hız sıfırlanır
        # (14 Ara: zeminin az göründüğü odada tek kabul edilen adımın hızı 40 sn boyunca birikip 15 m kaydırıyordu)
        self.hiz_omru, self._son_gecerli_t = hiz_omru, None
        self.onceki = None
        self.reddedilen = 0
        self.son = {}
        self.sure = defaultdict(list)          # aşama → ms listesi (ölçüm; ozet_sure ile okunur)
        # DOF yolu: noktalar zemin maskesinde dof_adim pikselde bir ızgaradan; her DOF karesinde güven >= dof_guven
        self.dof_adim, self.dof_guven = dof_adim, dof_guven
        self._tohum = None
        self._rng = np.random.default_rng(0)
        self._dyaw = None

    LK = dict(winSize=(21, 21), maxLevel=3, criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01))

    def guncelle(self, gri, maske, g, t, akislar=None, dyaw=None):
        """gri: (H, W) uint8, maske: 1 zemin, g: aşağı vektörü, t: zaman (sn). Dönüş: poz (x, y, yaw).
        akislar: verilirse (kartta) önceki işlenen kareden bu kareye kadar sıradaki DMPAC-DOF kareleri listesi;
        o zaman köşe arama + LK yerine zemin ızgarası DOF ile ilerletilir (gri kullanılmaz).
        dyaw: verilirse önceki çağrıdan bu yana jiroskopla ölçülen dönüş (radyan, yukarıdan bakınca saat yönü
        tersine +); dönüş görüntüden kestirilmez."""
        self._dyaw = dyaw
        if self.onceki is not None:
            dt = max(t - self.onceki[3], 1e-3)
            if akislar is None:
                olc = self._olc(*self.onceki[:3], gri, g)
            else:
                olc = self._olc_dof(self.onceki[2], g, akislar)
            if olc is not None and np.linalg.norm(olc[1]) <= self.vmax * dt and abs(olc[0]) <= self.wmax * dt:
                th, tr = olc
                self.hiz = np.array([tr[0] / dt, tr[1] / dt, th / dt])
                self.son["gecerli"] = True
                self._son_gecerli_t = t
            else:
                self.reddedilen += 1
                if self._son_gecerli_t is None or t - self._son_gecerli_t > self.hiz_omru:
                    self.hiz[:] = 0.0
                th, tr = self.hiz[2] * dt, self.hiz[:2] * dt
                if dyaw is not None:
                    th = dyaw
            x, y, yaw = self.poz
            c, s = math.cos(yaw), math.sin(yaw)
            self.poz = np.array([x + c * tr[0] - s * tr[1], y + s * tr[0] + c * tr[1], yaw + th])
        self.onceki = (gri, maske, g, t)
        if akislar is not None:
            self._tohum = self._izgara(maske)
        return self.poz.copy()

    def _izgara(self, maske):
        """Aşındırılmış zemin maskesinde dof_adim aralıklı ızgara noktaları (en çok n tane, rastgele seçilmiş)."""
        z = cv2.erode((maske == 1).astype(np.uint8), self.k)
        a = self.dof_adim
        v, u = np.nonzero(z[a // 2::a, a // 2::a])
        uv = np.c_[u * a + a // 2, v * a + a // 2].astype(np.float32)
        if len(uv) > self.n:
            uv = uv[self._rng.choice(len(uv), self.n, replace=False)]
        return uv

    def _olc_dof(self, g0, g1, akislar):
        self.son = {"nokta": 0, "ic": 0, "gecerli": False}
        if self._tohum is None or not len(akislar) or len(self._tohum) < self.min_ic:
            return None
        t1 = time.perf_counter()
        p1, iyi = _dof.izle(self._tohum, akislar, self.dof_guven)
        self.sure["akis"].append((time.perf_counter() - t1) * 1000)
        self.sure["nokta_sayisi"].append(int(iyi.sum()))
        self.sure["dof_kare"].append(len(akislar))
        return self._kati(g0, self._tohum[iyi], g1, p1[iyi])

    def ozet_sure(self):
        """Aşama başına ortalama ms ("tespit" yalnızca arama yapılan adımların ortalaması) ve sıfırla."""
        o = {k: float(np.mean(v)) for k, v in self.sure.items() if v}
        self.sure = defaultdict(list)
        return o

    def _olc(self, gri0, maske0, g0, gri1, g1):
        """Ham ölçüm: (dθ, dt) ya da None."""
        self.son = {"nokta": 0, "ic": 0, "gecerli": False}
        t0 = time.perf_counter()
        z = cv2.erode((maske0 == 1).astype(np.uint8), self.k)
        p0, self.izler = self.izler, None
        if p0 is not None:                       # izlenen noktalardan hâlâ (aşındırılmış) zemin üstünde olanlar
            uv = np.round(p0.reshape(-1, 2)).astype(int)
            ic = (uv[:, 0] >= 0) & (uv[:, 0] < z.shape[1]) & (uv[:, 1] >= 0) & (uv[:, 1] < z.shape[0])
            ic[ic] = z[uv[ic, 1], uv[ic, 0]] > 0
            p0 = p0[ic]
        self._yas += 1
        if p0 is None or len(p0) < max(self.min_ic, self.yenile_oran * self._bulunan) or (self.tespit_aralik and self._yas >= self.tespit_aralik):
            t1 = time.perf_counter()
            p0 = cv2.goodFeaturesToTrack(gri0, self.n, 0.01, 7, mask=z, blockSize=7)
            self.sure["tespit"].append((time.perf_counter() - t1) * 1000)
            self.tespit, self._yas = self.tespit + 1, 0
            self._bulunan = 0 if p0 is None else len(p0)
        self.sure["hazirlik"].append((time.perf_counter() - t0) * 1000)
        if p0 is None or len(p0) < self.min_ic:
            return None
        t1 = time.perf_counter()
        p1, s1, _ = cv2.calcOpticalFlowPyrLK(gri0, gri1, p0, None, **self.LK)
        p0r, s2, _ = cv2.calcOpticalFlowPyrLK(gri1, gri0, p1, None, **self.LK)
        iyi = (s1.ravel() == 1) & (s2.ravel() == 1) & (np.linalg.norm(p0 - p0r, axis=2).ravel() < 0.7)
        if self.izle:
            self.izler = np.ascontiguousarray(p1[iyi], dtype=np.float32)
        self.sure["akis"].append((time.perf_counter() - t1) * 1000)
        self.sure["nokta_sayisi"].append(len(p0))
        return self._kati(g0, p0.reshape(-1, 2)[iyi], g1, p1.reshape(-1, 2)[iyi])

    def _kati(self, g0, uv0, g1, uv1):
        """Eşleşen piksel çiftleri → zemine izdüşüm → RANSAC 2B katı dönüşüm → (dθ, dt) ya da None."""
        t2 = time.perf_counter()
        a = self.kb.zemine(g0, uv0)
        b = self.kb.zemine(g1, uv1)
        ok = np.isfinite(a).all(1) & np.isfinite(b).all(1) & (np.linalg.norm(a, axis=1) < self.menzil)
        a, b = a[ok], b[ok]
        self.son["nokta"] = len(a)
        if len(a) < self.min_ic:
            return None
        t3 = time.perf_counter()
        self.sure["zemine"].append((t3 - t2) * 1000)
        r = katı_2b(a, b, esik=0.02) if self._dyaw is None else oteleme_2b(a, b, self._dyaw, esik=0.02, rng=self._rng)
        self.sure["ransac"].append((time.perf_counter() - t3) * 1000)
        if r is None:
            return None
        th, t, ic = r
        self.son["ic"] = int(ic.sum())
        if ic.sum() < self.min_ic or ic.mean() < 0.5:
            return None
        return th, t
