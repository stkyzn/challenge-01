"""Çalışırken öğrenen başlık: Linux tarafı.

Model başlığı fark = w · F + b (zemin - engel logit farkı, F: 304 özellik). Öğrenme MCU R5F firmware'inde koşar
(mcu/r5f_imu/r5f_ogren.c, RPMsg uç noktası 15); burada örnekler yollanır, yeni ağırlık okunur. Aynı matematiğin
saf Python sürümü (PyOgrenici) PC'de benzetim ve R5F sonucunu doğrulamak için.

Protokol: mcu/r5f_imu/r5f_ogren_protokol.h (iletiler en çok 496 bayt).
"""
import glob
import os
import select
import struct

import numpy as np

SIHIRLI = 0x4E52474F
OZ = 304
PARCA = 100
BASLA, ORNEK, GUNCELLE, SIFIRLA, AGIRLIK = 1, 2, 3, 4, 10


def nicemle(X):
    """Satır başına int8 nicemleme: x ≈ q · olcek (R5F'e giden biçim)."""
    X = np.asarray(X, np.float32)
    olcek = np.maximum(np.abs(X).max(1), 1e-6) / 127.0
    q = np.clip(np.round(X / olcek[:, None]), -127, 127).astype(np.int8)
    return q, olcek.astype(np.float32)


class PyOgrenici:
    """r5f_ogren.c'nin birebir Python karşılığı (float32)."""

    def __init__(self, w0, oran=0.002, bag=0.01, sinir=0.5):
        self.w0 = np.asarray(w0, np.float32).copy()
        self.w = self.w0.copy()
        self.oran, self.bag, self.sinir = np.float32(oran), np.float32(bag), np.float32(sinir)
        self.surum = 0
        self.son = {}

    def guncelle(self, q, olcek, y):
        X = np.asarray(q, np.float32) * np.asarray(olcek, np.float32)[:, None]
        y = np.asarray(y, np.float32)
        s = X @ self.w[:OZ] + self.w[OZ]
        s0 = X @ self.w0[:OZ] + self.w0[OZ]
        io = float(((s > 0) == (y > 0)).mean()); i0 = float(((s0 > 0) == (y > 0)).mean())
        e = (1.0 / (1.0 + np.exp(-np.clip(s, -30, 30))) - y) / len(y)
        g = np.concatenate([X.T @ e, [e.sum()]]).astype(np.float32)
        self.w -= self.oran * (g + self.bag * (self.w - self.w0))
        d = np.linalg.norm(self.w - self.w0); n0 = np.linalg.norm(self.w0)
        if d > self.sinir * n0 > 0:
            self.w = self.w0 + (self.sinir * n0 / d) * (self.w - self.w0)
        self.surum += 1
        self.son = dict(ornek=len(y), sgd_us=0, kayma=float(np.linalg.norm(self.w - self.w0) / n0),
                        isabet_once=io, isabet_w0=i0)
        return self.w

    def sifirla(self):
        self.w = self.w0.copy(); self.surum += 1


def r5f_cihazi(uc=15):
    """MCU R5F'in (79000000.r5f) uç nokta `uc` için rpmsg_char aygıtı."""
    for d in sorted(glob.glob("/sys/class/rpmsg/rpmsg[0-9]*")):
        yol = os.path.realpath(d)
        if "79000000.r5f" in yol and yol.endswith(f".rpmsg_chrdev.-1.{uc}/rpmsg/{os.path.basename(d)}"):
            return "/dev/" + os.path.basename(d)
    for d in sorted(glob.glob("/sys/class/rpmsg/rpmsg[0-9]*")):   # sysfs düzeni farklıysa gevşek eşleşme
        yol = os.path.realpath(d)
        if "79000000.r5f" in yol and f"rpmsg_chrdev.-1.{uc}" in yol:
            return "/dev/" + os.path.basename(d)
    return None


class R5fOgrenici:
    """Öğrenmeyi MCU R5F'e yaptırır. guncelle() örnekleri yollar, SGD'yi başlatır ve yeni ağırlığı bekler."""

    def __init__(self, w0, oran=0.002, bag=0.01, sinir=0.5, cihaz=None, bekle=1.0):
        cihaz = cihaz or r5f_cihazi()
        if not cihaz:
            raise RuntimeError("MCU R5F öğrenici uç noktası (15) yok: önce `sudo bash mcu/r5f_imu/r5f.sh yukle`")
        self.fd = os.open(cihaz, os.O_RDWR)
        self.cihaz, self.bekle = cihaz, bekle
        self.w0 = np.asarray(w0, np.float32).copy()
        self.w = self.w0.copy(); self.surum = -1; self.son = {}
        for p in range(4):
            parca = self.w0[p * PARCA:(p + 1) * PARCA]
            os.write(self.fd, struct.pack("<IHHfffI", SIHIRLI, BASLA, p, oran, bag, sinir, len(parca)) + parca.tobytes())
        self._oku(0)

    def _oku(self, surum_en_az):
        """AGIRLIK yanıtının 4 parçasını toplar."""
        parcalar = {}
        while True:
            r, _, _ = select.select([self.fd], [], [], self.bekle)
            if not r:
                raise TimeoutError("R5F öğrenici yanıt vermedi")
            m = os.read(self.fd, 512)
            sih, kom, parca, surum, n, ornek, us, kayma, io, i0 = struct.unpack_from("<IHHIIIIfff", m)
            if sih != SIHIRLI or kom != AGIRLIK or surum < surum_en_az:
                continue
            parcalar[parca] = np.frombuffer(m, np.float32, n, 36)
            if len(parcalar) == 4:
                self.w = np.concatenate([parcalar[i] for i in range(4)]).astype(np.float32)
                self.surum = surum
                self.son = dict(ornek=ornek, sgd_us=us, kayma=kayma, isabet_once=io, isabet_w0=i0)
                return self.w

    def guncelle(self, q, olcek, y):
        for qi, oi, yi in zip(q[:256], olcek[:256], y[:256]):
            os.write(self.fd, struct.pack("<IHHf", SIHIRLI, ORNEK, int(yi), float(oi)) + qi.astype(np.int8).tobytes())
        os.write(self.fd, struct.pack("<IHH", SIHIRLI, GUNCELLE, 0))
        return self._oku(self.surum + 1)

    def sifirla(self):
        os.write(self.fd, struct.pack("<IHH", SIHIRLI, SIFIRLA, 0))
        return self._oku(self.surum + 1)

    def kapat(self):
        os.close(self.fd)


# ---------------- sahte etiket: düzlem akışı geometrisi (araclar/c7x_geometri ile aynı model) ----------------
HG, WG = 72, 128                                   # özellik/hücre ızgarası (512x288 girdinin 1/4'ü)


def _taban():
    y, x = np.mgrid[0:HG, 0:WG].astype(np.float32)
    x = (x - WG / 2) / (WG / 2); y = (y - HG / 2) / (WG / 2)
    z, o = np.zeros_like(x), np.ones_like(x)
    return np.stack([o, x, y, z, z, z, x * x, x * y]), np.stack([z, z, z, o, x, y, x * y, y * y])


BU, BV = _taban()
_A = np.concatenate([BU.reshape(8, -1).T, BV.reshape(8, -1).T], 0)
_A64 = _A.astype(np.float64)


def kestir(F, maske, tur=4):
    """8 parametreli düzlem akışı, maske (model "zemin") hücrelerinde sağlam en küçük kareler.
    Normal denklemlerle (8x8) çözülür: A53'te lstsq'tan ~10x hızlı, sonuç aynı (koordinatlar normalize)."""
    y = np.concatenate([F[0].ravel(), F[1].ravel()]).astype(np.float64)
    m = maske.ravel()
    ic = m.copy()
    a = None
    for _ in range(tur):
        if ic.sum() < 100:
            return None
        sec = np.concatenate([ic, ic])
        As = _A64[sec]
        a = np.linalg.solve(As.T @ As + 1e-9 * np.eye(8), As.T @ y[sec])
        r = np.abs(_A64 @ a - y).reshape(2, -1).sum(0)
        esik = max(3.0 * np.median(r[m]), 0.3)
        ic = m & (r < esik)
    return a.astype(np.float32)


def sahte_etiket(akis, d0, rng, t_abs=0.6, t_rel=0.35, m_min=1.5, n=128):
    """akis: (2, 72, 128) hücre akışı (hücre biriminde); d0: (72, 128) orijinal başlığın logit farkı.
    Zemin: artık < 0,5·eşik; engel: artık > 2·eşik; yalnız yeterli paralakslı hücreler (|beklenen akış| > m_min).
    Karar sınırına yakın hücreler öncelikli seçilir. → (hücre indisleri, etiketler) ya da None."""
    import cv2
    par = kestir(akis, d0 > 0)
    if par is None:
        return None
    bu = np.tensordot(par, BU, 1); bv = np.tensordot(par, BV, 1)
    r = cv2.medianBlur((np.abs(akis[0] - bu) + np.abs(akis[1] - bv)).astype(np.float32), 3)
    bek = np.abs(bu) + np.abs(bv)
    if np.median(bek) < 0.3:                       # neredeyse duruyor: paralaks yok
        return None
    esik = t_abs + t_rel * bek
    ok = bek > m_min
    zem = np.flatnonzero((ok & (r < 0.5 * esik)).ravel()); eng = np.flatnonzero((ok & (r > 2.0 * esik)).ravel())
    if len(zem) < 5 or len(eng) < 5:
        return None
    idx = np.concatenate([zem, eng]); y = np.concatenate([np.ones(len(zem)), np.zeros(len(eng))])
    # karar sınırına yakın hücreler öncelikli: olasılık ∝ exp(-|d0|/2), yerine koymadan. Gumbel-top-k ile (aynı dağılım;
    # rng.choice(replace=False, p=…) A53'te binlerce adayda ~300 ms sürüyordu)
    anahtar = -np.abs(d0.ravel()[idx]) / 2.0 - np.log(-np.log(rng.random(len(idx))))
    k = min(n, len(idx))
    sec = np.argpartition(-anahtar, k - 1)[:k]
    return idx[sec], y[sec].astype(np.uint8)


def dof_hucre_akisi(akislar, w_img, h_img):
    """DMPAC-DOF kareleri (önceki işlenen kareden bu kareye) → hücre akışı (2, 72, 128), hücre biriminde.
    Hücre merkezleri DOF ile ilerletilir (dof.izle); toplam kayma ters çevrilir (şimdiki → önceki, benzetimdeki DIS
    yönü) ve yaklaşık olarak şimdiki karenin hücresine yazılır. Güveni düşük hücreler NaN değil: kestirimde
    sağlam en küçük kareler ayıklar."""
    from kroki.sources import dof as _dof
    sx, sy = w_img / WG, h_img / HG
    yy, xx = np.mgrid[0:HG, 0:WG]
    uv = np.c_[(xx.ravel() + 0.5) * sx - 0.5, (yy.ravel() + 0.5) * sy - 0.5].astype(np.float32)
    son, _ = _dof.izle(uv, akislar, min_guven=0)
    d = -(son - uv)
    return np.stack([(d[:, 0] / sx).reshape(HG, WG), (d[:, 1] / sy).reshape(HG, WG)]).astype(np.float32)


def ornek_ozellik(F, idx):
    """F: (304, h, w) özellik (tam 72x128 ya da 2x2 havuzlu 36x64); idx: 72x128 ızgarasında hücre indisleri → (n, 304)."""
    h, w = F.shape[1:]
    i, j = np.divmod(np.asarray(idx), WG)
    return F.reshape(OZ, -1)[:, (i * h // HG) * w + (j * w // WG)].T


class CanliOgrenme:
    """Uygulamada çalışırken öğrenme: ayrı iş parçacığı. ver() en yeni (özellik, d0, akış) üçlüsünü bırakır (eskisi
    işlenmemişse üzerine yazılır: öğrenme hiçbir zaman ana döngüyü bekletmez). Ağırlık agirlik() ile okunur."""

    def __init__(self, w0, arka="r5f", oran=0.002, bag=0.01, sinir=0.5, en_az_aralik=0.5):
        import threading
        self.en_az_aralik, self.son_is = en_az_aralik, 0.0   # öğrenme en çok ~2 Hz: A53'ü ana döngüden çalmasın
        self.og = R5fOgrenici(w0, oran, bag, sinir) if arka == "r5f" else PyOgrenici(w0, oran, bag, sinir)
        self.arka = arka
        self.w0 = np.asarray(w0, np.float32)
        self.wb = self.w0.copy()
        self.kilit = threading.Lock(); self.olay = threading.Event()
        self.is_ = None; self.calis = True
        self.guncelleme = self.etiketsiz = 0; self.sure_ms = []
        self.rng = np.random.default_rng(0)
        self.t = threading.Thread(target=self._dongu, daemon=True); self.t.start()

    def hazir_mi(self):
        """Yeni iş alınacak mı (en az aralık geçti mi)? Akış hesaplanmadan önce sorulur, gereksiz iş yapılmaz."""
        import time
        return time.monotonic() - self.son_is >= self.en_az_aralik

    def agirlik(self):
        with self.kilit:
            return self.wb

    def ver(self, F, akis, gri=None, d0=None):
        """F: (304, h, w) özellik; akis: (2, 72, 128) hücre akışı (DOF) ya da None → gri karelerden DIS (PC);
        d0: orijinal başlığın logit farkı (72, 128); verilmezse F'den hesaplanır (yalnız tam boy F ile)."""
        import time
        if akis is not None and time.monotonic() - self.son_is < self.en_az_aralik:
            return
        self.son_is = time.monotonic()
        with self.kilit:
            self.is_ = (F, akis, gri, d0)
        self.olay.set()

    def _dongu(self):
        import time
        while self.calis:
            if not self.olay.wait(0.2):
                continue
            self.olay.clear()
            with self.kilit:
                is_, self.is_ = self.is_, None
            if is_ is None:
                continue
            F, akis, gri, d0 = is_
            t0 = time.perf_counter()
            if akis is None:
                import cv2
                onceki, self.gri_onceki = getattr(self, "gri_onceki", None), gri
                if onceki is None or onceki.shape != gri.shape:
                    continue
                if not hasattr(self, "dis"):
                    self.dis = cv2.DISOpticalFlow_create(cv2.DISOPTICAL_FLOW_PRESET_MEDIUM)
                ak = self.dis.calc(gri, onceki, None)
                ol = gri.shape[1] / WG
                akis = (cv2.resize(ak, (WG, HG), interpolation=cv2.INTER_AREA) / ol).transpose(2, 0, 1)
            if d0 is None:                   # orijinal başlık: etiket seçimi
                d0 = (self.w0[:OZ] @ F.reshape(OZ, -1) + self.w0[OZ]).reshape(HG, WG)
            et = sahte_etiket(akis, d0, self.rng)
            if et is None:
                self.etiketsiz += 1
                continue
            idx, y = et
            q, ol = nicemle(ornek_ozellik(F, idx))
            w = self.og.guncelle(q, ol, y)
            with self.kilit:
                self.wb = np.asarray(w, np.float32).copy()
            self.guncelleme += 1
            self.sure_ms.append((time.perf_counter() - t0) * 1e3)

    def ozet(self):
        s = self.og.son
        return (f"öğrenme ({'MCU R5F' if self.arka == 'r5f' else 'Python'}): {self.guncelleme} güncelleme, "
                f"etiketsiz kare {self.etiketsiz}, kayma {s.get('kayma', 0):.4f}, R5F SGD {s.get('sgd_us', 0)} us, "
                f"iş süresi ort {np.mean(self.sure_ms) if self.sure_ms else 0:.1f} ms")

    def kapat(self):
        self.calis = False
        self.t.join(1.0)
        if hasattr(self.og, "kapat"):
            self.og.kapat()
