"""Yol planlama (docs/KROKI_TALIMATLAR.md bölüm 7): mesafe dönüşümüyle güvenlik maliyeti + 8 komşulu A*.

  d(n): hücrenin en yakın DOLU hücreye uzaklığı (m), cv2.distanceTransform.
  d(n) < r_robot → yasak (engeller robot yarıçapı kadar şişirilir).
  c(n) = 1 + λ·exp(−d(n)/σ)   (engellere yakın geçmek pahalı)
  Bilinmeyen hücre: bilinmeyen="pahali" → c(n) · bilinmeyen_kat; "yasak" → girilmez.
  Sezgisel: Öklid uzaklığı (hücre) — c(n) ≥ 1 olduğu için kabul edilebilir (optimal yol).
Planlama, bilinen bölgenin sınır kutusu + pay ile kırpılmış alt gridde yapılır (hız).
Hedef hücresi yasaksa (engelin üstünde ya da r_robot'tan yakın; ör. yanlış "engel" kararı, odometri kayması)
hedef_esnek_m içindeki en yakın serbest hücreye planlanır; o da yoksa yol yok.
A* çekirdeği C'de (src/kroki/c/astar.c, araclar/c_derle.sh); .so yoksa aynı algoritmanın Python sürümü kullanılır.
"""
import ctypes
import heapq
import math
import platform
from pathlib import Path

import cv2
import numpy as np

_LIB = None
_so = Path(__file__).resolve().parent / "c" / f"libkroki_astar_{platform.machine()}.so"
if _so.exists():
    _LIB = ctypes.CDLL(str(_so))
    _LIB.kroki_astar.restype = ctypes.c_int
    _LIB.kroki_astar.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int,
                                 ctypes.c_int, ctypes.c_int, ctypes.c_void_p, ctypes.c_int]
else:
    import warnings
    warnings.warn(f"{_so.name} yok: A* Python sürümüyle çalışacak (~35x yavaş); araclar/c_derle.sh ile derleyin")

KOMSU = [(-1, -1, math.sqrt(2)), (-1, 0, 1.0), (-1, 1, math.sqrt(2)), (0, -1, 1.0), (0, 1, 1.0),
         (1, -1, math.sqrt(2)), (1, 0, 1.0), (1, 1, math.sqrt(2))]


class Planlayici:
    def __init__(self, hucre=0.05, r_robot=0.25, lam=10.0, sigma=0.3, bilinmeyen="pahali", bilinmeyen_kat=4.0,
                 pay_m=1.0, c_kullan=True, hedef_esnek_m=0.6):
        self.s, self.r, self.lam, self.sigma = hucre, r_robot, lam, sigma
        self.c = c_kullan and _LIB is not None
        self.bilinmeyen, self.bk = bilinmeyen, bilinmeyen_kat
        self.pay = int(round(pay_m / hucre))
        self.esnek = int(round(hedef_esnek_m / hucre))

    def maliyet(self, sinif):
        """sinif: -1 bilinmiyor, 0 boş, 1 dolu → (maliyet haritası float32, yasak bool, d metre)."""
        d = cv2.distanceTransform((sinif != 1).astype(np.uint8), cv2.DIST_L2, 5) * self.s
        c = 1.0 + self.lam * np.exp(-d / self.sigma)
        yasak = d < self.r
        if self.bilinmeyen == "yasak":
            yasak |= sinif == -1
        else:
            c = np.where(sinif == -1, c * self.bk, c)
        return c.astype(np.float32), yasak, d

    def planla(self, sinif, bas, hedef):
        """bas, hedef: (satır, sütun). Dönüş: [(satır, sütun), ...] ya da None."""
        bilinen = np.argwhere(sinif != -1)
        pts = np.vstack([bilinen, [bas], [hedef]]) if len(bilinen) else np.array([bas, hedef])
        r0, c0 = np.maximum(pts.min(0) - self.pay, 0)
        r1, c1 = np.minimum(pts.max(0) + self.pay + 1, sinif.shape)
        alt = sinif[r0:r1, c0:c1]
        cost, yasak, _ = self.maliyet(alt)
        b = (bas[0] - r0, bas[1] - c0)
        h = (hedef[0] - r0, hedef[1] - c0)
        # başlangıç çevresi: odometri gürültüsüyle robot "duvarın içinde" görünebilir → yarıçap kadar serbest bırak
        rr = int(math.ceil(self.r / self.s))
        yasak[max(b[0] - rr, 0):b[0] + rr + 1, max(b[1] - rr, 0):b[1] + rr + 1] = False
        if yasak[h]:
            h = self._serbest_komsu(yasak, h)
            if h is None:
                return None
        yol = self._astar_c(cost, yasak, b, h) if self.c else self._astar(cost, yasak, b, h)
        return None if yol is None else [(r + r0, c + c0) for r, c in yol]

    def _serbest_komsu(self, yasak, h):
        """h çevresinde (self.esnek hücre yarıçapı) en yakın yasak olmayan hücre ya da None."""
        R = self.esnek
        r0, c0 = max(h[0] - R, 0), max(h[1] - R, 0)
        rr, cc = np.nonzero(~yasak[r0:h[0] + R + 1, c0:h[1] + R + 1])
        if not len(rr):
            return None
        d = (rr + r0 - h[0]) ** 2 + (cc + c0 - h[1]) ** 2
        k = int(np.argmin(d))
        return (int(rr[k] + r0), int(cc[k] + c0)) if d[k] <= R * R else None

    @staticmethod
    def _astar_c(cost, yasak, b, h):
        cost = np.ascontiguousarray(cost, np.float32)
        yasak = np.ascontiguousarray(yasak, np.uint8)
        H, W = cost.shape
        out = np.empty(H * W, np.int32)
        L = _LIB.kroki_astar(cost.ctypes.data, yasak.ctypes.data, H, W, int(b[0]), int(b[1]), int(h[0]), int(h[1]),
                             out.ctypes.data, H * W)
        if L < 0:
            return None
        return [divmod(int(i), W) for i in out[:L]]

    @staticmethod
    def _astar(cost, yasak, b, h):
        H, W = cost.shape
        g = np.full((H, W), np.inf, np.float64)
        ata = np.full((H, W), -1, np.int64)
        kapali = np.zeros((H, W), bool)
        g[b] = 0.0
        acik = [(math.hypot(b[0] - h[0], b[1] - h[1]), b[0], b[1])]
        while acik:
            _, r, c = heapq.heappop(acik)
            if kapali[r, c]:
                continue
            if (r, c) == h:
                yol = [(r, c)]
                i = ata[r, c]
                while i >= 0:
                    yol.append(divmod(int(i), W))
                    i = ata[yol[-1]]
                return yol[::-1]
            kapali[r, c] = True
            for dr, dc, l in KOMSU:
                nr, nc = r + dr, c + dc
                if 0 <= nr < H and 0 <= nc < W and not yasak[nr, nc] and not kapali[nr, nc]:
                    yeni = g[r, c] + l * 0.5 * (cost[r, c] + cost[nr, nc])
                    if yeni < g[nr, nc]:
                        g[nr, nc] = yeni
                        ata[nr, nc] = r * W + c
                        heapq.heappush(acik, (yeni + math.hypot(nr - h[0], nc - h[1]), nr, nc))
        return None

    def kesif_hedefi(self, sinif, bas, yaw, menzil_m=5.0, aci=30.0):
        """Hedef verilmezse: robotun önündeki ±aci içinde, yasak olmayan, en uzak BOŞ hücre."""
        _, yasak, _ = self.maliyet(sinif)
        r, c = np.nonzero((sinif == 0) & ~yasak)
        if not len(r):
            return None
        dx = (c - bas[1]) * self.s                   # grid: sütun → +x, satır → −y
        dy = (bas[0] - r) * self.s
        mesafe = np.hypot(dx, dy)
        fark = np.abs(np.angle(np.exp(1j * (np.arctan2(dy, dx) - yaw))))
        ok = (mesafe <= menzil_m) & (fark <= math.radians(aci))
        if not ok.any():
            return None
        i = np.argmax(np.where(ok, mesafe, -1))
        return int(r[i]), int(c[i])


def yon_onerisi(yol, yaw, hucre, adim_m=1.0):
    """Yolun ilk ~adim_m metresi → ('sola 20° dön, 1.0 m ilerle' metni, açı derece, mesafe m)."""
    if not yol or len(yol) < 2:
        return "yol yok", 0.0, 0.0
    p = np.array(yol, np.float64)
    seg = np.r_[0, np.cumsum(np.hypot(*np.diff(p, axis=0).T)) * hucre]
    j = int(np.searchsorted(seg, adim_m))
    j = min(max(j, 1), len(p) - 1)
    dx, dy = (p[j, 1] - p[0, 1]) * hucre, (p[0, 0] - p[j, 0]) * hucre
    a = math.degrees(math.atan2(math.sin(math.atan2(dy, dx) - yaw), math.cos(math.atan2(dy, dx) - yaw)))
    m = float(seg[j])
    if abs(a) < 10:
        return f"duz {m:.1f} m ilerle", a, m
    return f"{'sola' if a > 0 else 'saga'} {abs(a):.0f} derece don, {m:.1f} m ilerle", a, m
