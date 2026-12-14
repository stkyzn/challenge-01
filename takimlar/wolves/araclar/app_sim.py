"""YALNIZCA TEST: kroki.app'i PC'deki 3D simülasyonla çalıştırır (araclar/sim/, başlatıcı araclar/sim_baslat.sh).

Simülasyon (tarayıcı) robot kamerasının görüntüsünü PC'deki araclar/sim/sunucu.py'ye gönderir; bu betik kartta
kareleri oradan çeker (HTTP, kare başına gerçek poz + kamera eğimi başlıklarda). Zincirin geri kalanı canlı
sistemle aynıdır: TIDL zemin modeli (C7x) → kuş bakışı → odometri → kroki → A*. Farklar:
  - görüntü VPU/MSC yerine HTTP'den gelir (JPEG çözme ARM'da), DOF yok → odometri akışı OpenCV LK;
  - eğim kartın IMU'su yerine simülasyondan (kare başına), jiroskop dönüşü gerçek pozdan (--sim-jiro 1);
  - gerçek poz bilindiği için odometri hatası ölçülür; --poz gercek (ya da /poz?tur=gercek) ile kroki gerçek
    pozla kurulur → A* odometri hatasından bağımsız denenir.
Kartta (root + /opt/t3-edgeai-env, takım klasöründe):
  PYTHONPATH=src python3 araclar/app_sim.py --sim http://192.168.7.60:8090 --yayin 8080 --hedef nokta --h 0.5
"""
import argparse
import collections
import math
import sys
import threading
import time
import urllib.error
import urllib.request

import cv2
import numpy as np

from kroki import app


def varsayilan_ag_gecidi():
    """Kartın varsayılan ağ geçidi (USB-C bağlantısında PC'nin adresi)."""
    try:
        for l in open("/proc/net/route").readlines()[1:]:
            f = l.split()
            if f[1] == "00000000":
                return ".".join(str(int(f[2][i:i + 2], 16)) for i in (6, 4, 2, 0))
    except (OSError, IndexError, ValueError):
        pass
    return "192.168.7.60"


class SimKaynak:
    """PC sunucusundan sıradaki kareyi uzun sorguyla (long-poll) çeker; VideoSource arayüzü (read/close/pos)."""
    backend = "sim"

    def __init__(self, url, size):
        self.url, self.size = url.rstrip("/"), tuple(size)
        self.sira, self.pos = 0, None
        self._bilgi = collections.OrderedDict()   # pos (sim zamanı) → (gerçek poz, eğim)
        self._kilit = threading.Lock()
        self._kapali = False
        self._uyari = 0.0

    def read(self):
        while not self._kapali:
            try:
                with urllib.request.urlopen(f"{self.url}/kare?son={self.sira}", timeout=3) as r:
                    if r.status != 200:
                        continue
                    j, hd = r.read(), r.headers
            except (urllib.error.URLError, OSError, TimeoutError) as e:
                if time.monotonic() - self._uyari > 5:
                    print(f"UYARI: simülasyon sunucusuna ulaşılamıyor ({self.url}): {e}", flush=True)
                    self._uyari = time.monotonic()
                time.sleep(0.2)
                continue
            bgr = cv2.imdecode(np.frombuffer(j, np.uint8), cv2.IMREAD_COLOR)
            if bgr is None:
                continue
            if (bgr.shape[1], bgr.shape[0]) != self.size:
                bgr = cv2.resize(bgr, self.size, interpolation=cv2.INTER_AREA)
            self.sira = int(hd["X-Sira"])
            self.pos = float(hd["X-Zaman"])
            with self._kilit:
                self._bilgi[self.pos] = (tuple(float(v) for v in hd["X-Poz"].split(",")), float(hd["X-Egim"]))
                while len(self._bilgi) > 256:
                    self._bilgi.popitem(last=False)
            return True, cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), time.monotonic()
        return False, None, time.monotonic()

    def bilgi(self, pos):
        with self._kilit:
            return self._bilgi.get(pos)

    def close(self):
        self._kapali = True


class SimEgim:
    """Eğim (aşağı vektörü) karenin eğim başlığından; jiroskop dönüşü ardışık gerçek pozlardan."""
    ad = "sim"

    def __init__(self, kaynak, egim0, jiro):
        self.k, self.egim0, self.jiro = kaynak, egim0, jiro
        self.sifirla()

    def sifirla(self):
        self._son_yaw = None

    def oku(self, ts, pos):
        b = self.k.bilgi(pos)
        egim = b[1] if b else self.egim0
        dyaw = None
        if self.jiro and b:
            yaw = b[0][2]
            dyaw = 0.0 if self._son_yaw is None else math.remainder(yaw - self._son_yaw, 2 * math.pi)
            self._son_yaw = yaw
        return app.g_sabit(egim, 0.0), ts, egim, dyaw

    def gercek_poz(self, ts, pos):
        b = self.k.bilgi(pos)
        return b[0] if b else None

    def kapat(self):
        pass


def main():
    if "-h" in sys.argv or "--help" in sys.argv:
        print(__doc__)
        app.main(["--help"], egim_kaynagi=object())
    ap = argparse.ArgumentParser(add_help=False)
    ap.add_argument("--sim", default=f"http://{varsayilan_ag_gecidi()}:8090", help="PC simülasyon sunucusu")
    ap.add_argument("--yatay-fov", type=float, default=70.0, help="sim kamerasının yatay görüş açısı (°)")
    ap.add_argument("--egim", type=float, default=15.0, help="kare başlığı yoksa kamera eğimi (°, aşağı +)")
    ap.add_argument("--sim-jiro", type=int, choices=(0, 1), default=1,
                    help="1: odometri dönüşü gerçek pozdan (kartın jiroskobu gibi), 0: görüntüden")
    a, kalan = ap.parse_known_args()
    W, H = 512, 288
    f = (W / 2) / math.tan(math.radians(a.yatay_fov) / 2)
    K = np.array([[f, 0, (W - 1) / 2], [0, f, (H - 1) / 2], [0, 0, 1]])
    src = SimKaynak(a.sim, (W, H))
    print(f"simülasyon: {a.sim} | yatay FOV {a.yatay_fov}° (fx {f:.1f})", flush=True)
    app.main(["--source", f"sim:{a.sim}", "--akis", "lk"] + kalan, egim_kaynagi=SimEgim(src, a.egim, a.sim_jiro),
             kamera=(K, (W, H)), kaynak=src)


if __name__ == "__main__":
    sys.exit(main())
