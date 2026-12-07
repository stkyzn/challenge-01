"""KROKİ ana uygulaması: canlı kaynak → zemin modeli (TIDL) → tutum → kuş bakışı → odometri → kroki → A* → pano.

İş parçacıkları (docs/KROKI_TALIMATLAR.md bölüm 8):
  - görüntü: LatestFrame (yalnızca en son kare; birikme yok)
  - ana döngü: model + tutum + IPM + odometri + kroki güncelleme + pano
  - planlayıcı: kroki anlık görüntüsü üzerinde A* (C çekirdeği ctypes ile GIL'i bırakır), ~planla_sn'de bir
Tutum kaynağı (--imu):
  tum:<dizin>          TUM accelerometer.txt, video medya zamanına hizalı (CsvImu; 1 Ara kararı)
  sabit:<eğim>,<yuv>   sabit eğim/yuvarlanma (derece) — tekerlekli düzenek, eğim bir kez ölçülür
  (kartın canlı IMU'su — ICM-20948 — USB kamera düzeneği gelince eklenecek)
Görüntüleme: --yayin PORT (MJPEG, PC tarayıcısı http://192.168.7.2:PORT/), --kayit DOSYA, yoksa yalnızca terminal.

Kartta (root + source /opt/t3-edgeai-env, takım klasöründe):
  PYTHONPATH=src timeout -s INT 300 python3 -m kroki.app --source file:/home/gemstone/videolar/pioneer_360.mp4 \\
      --imu tum:/home/gemstone/videolar/tum_pioneer_360 --yayin 8080 --sure 280
PC'de (CPU):
  PYTHONPATH=src ~/Projects/egitim-venv/bin/python -m kroki.app --cpu --source file:$HOME/Projects/videolar/pioneer_360.mp4 \\
      --imu tum:$HOME/Projects/videolar/rgbd_dataset_freiburg2_pioneer_360 --yayin 8080
"""
import argparse
import math
import signal
import threading
import time
from pathlib import Path

import cv2
import numpy as np

from kroki.attitude import Tutum, yukle_R_cam_imu
from kroki.geometry import KusBakisi, K_olcekle
from kroki.occupancy import Kroki
from kroki.odometry import ZeminOdometri
from kroki.planner import Planlayici, yon_onerisi
from kroki.sources.video import LatestFrame, open_source
from kroki.tools.canli import Yayin, oturum
from kroki.viz import kroki_ciz, pano

KOK = Path(__file__).resolve().parents[2]
K_TUM = np.array([[525.0, 0, 319.5], [0, 525.0, 239.5], [0, 0, 1]])  # TUM ROS varsayılanı, 640x480
_dur = False


def _sinyal(_s, _f):
    global _dur
    _dur = True


def g_sabit(egim, yuv):
    """attitude.Tutum.egim / yuvarlanma tanımlarının tersi → kamera çerçevesinde aşağı vektörü."""
    p, r = math.radians(egim), math.radians(yuv)
    return np.array([-math.cos(p) * math.sin(r), math.cos(p) * math.cos(r), math.sin(p)])


class PlanIsi(threading.Thread):
    def __init__(self, pl, kr, hedef_modu, aralik):
        super().__init__(daemon=True)
        self.pl, self.kr, self.mod, self.aralik = pl, kr, hedef_modu, aralik
        self.kilit = threading.Lock()
        self.girdi = None                     # (sinif, bas, yaw)
        self.sonuc = {"yol": None, "hedef": None, "oneri": "", "yasak": None, "ms": 0.0}
        self.calis = True

    def ver(self, sinif, bas, yaw):
        with self.kilit:
            self.girdi = (sinif, bas, yaw)

    def run(self):
        while self.calis:
            with self.kilit:
                g, self.girdi = self.girdi, None
            if g is None:
                time.sleep(0.02)
                continue
            sinif, bas, yaw = g
            t0 = time.perf_counter()
            if self.mod == "baslangic":
                r, c, _ = self.kr.dunyadan(np.zeros((1, 2)))
                hedef = (int(r[0]), int(c[0]))
            else:
                hedef = self.pl.kesif_hedefi(sinif, bas, yaw)
            yol = self.pl.planla(sinif, bas, hedef) if hedef is not None else None
            _, yasak, _ = self.pl.maliyet(sinif)
            oneri = yon_onerisi(yol, yaw, self.kr.s)[0] if yol else "yol bulunamadi"
            with self.kilit:
                self.sonuc = {"yol": yol, "hedef": hedef, "oneri": oneri, "yasak": yasak,
                              "ms": (time.perf_counter() - t0) * 1000}
            time.sleep(self.aralik)

    def al(self):
        with self.kilit:
            return dict(self.sonuc)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--source", required=True, help="file:… | v4l2:/dev/videoN | url:…")
    ap.add_argument("--backend", default="auto", choices=("auto", "gst", "cv"))
    ap.add_argument("--loop", action="store_true")
    ap.add_argument("--onnx", default=str(KOK / "model" / "kroki_seg.onnx"))
    ap.add_argument("--artifacts", default=str(KOK / "model" / "artifacts"))
    ap.add_argument("--cpu", action="store_true", help="TIDL yerine yalnızca CPU (PC'de)")
    ap.add_argument("--imu", required=True, help="tum:<dizin> | sabit:<eğim>,<yuvarlanma>")
    ap.add_argument("--h", type=float, default=0.60, help="kamera yüksekliği (m)")
    ap.add_argument("--kaynak-boyut", default="640x480", help="kameranın özgün çözünürlüğü (K ölçeklemesi için)")
    ap.add_argument("--hedef", choices=("baslangic", "kesif"), default="baslangic")
    ap.add_argument("--bilinmeyen", choices=("pahali", "yasak"), default="pahali")
    ap.add_argument("--planla-sn", type=float, default=0.3)
    ap.add_argument("--yayin", type=int, default=0)
    ap.add_argument("--kayit", default="")
    ap.add_argument("--sure", type=float, default=0.0)
    a = ap.parse_args()

    signal.signal(signal.SIGINT, _sinyal)
    signal.signal(signal.SIGTERM, _sinyal)
    sess = oturum(a.onnx, a.artifacts, a.cpu)
    giris = sess.get_inputs()[0].name
    H, W = sess.get_inputs()[0].shape[2:]
    etiket = "TIDL" if sess.get_providers()[0].startswith("TIDL") else "CPU"
    kw, kh = map(int, a.kaynak_boyut.split("x"))
    kb = KusBakisi(K_olcekle(K_TUM, (kw, kh), (W, H)), a.h)

    tur, _, arg = a.imu.partition(":")
    imu = tutum = g_sbt = None
    if tur == "tum":
        from kroki.sources.imu import CsvImu
        imu = CsvImu(Path(arg).expanduser())
        tutum = Tutum(yukle_R_cam_imu(KOK / "config" / "kroki.yaml"))
    elif tur == "sabit":
        e, r = map(float, arg.split(","))
        g_sbt = g_sabit(e, r)
    else:
        raise SystemExit(f"bilinmeyen --imu: {a.imu}")

    src = open_source(a.source, size=(W, H), backend=a.backend, loop=a.loop)
    lf = LatestFrame(src)
    yayin = Yayin(a.yayin) if a.yayin else None
    print(f"model {etiket} {W}x{H} | kaynak {a.source} ({src.backend}) | tutum {tur} | h {a.h} m"
          + (f" | yayın http://<kart-ip>:{a.yayin}/" if yayin else ""), flush=True)

    def yeni_harita():
        return ZeminOdometri(kb), Kroki()

    odo, kr = yeni_harita()
    pl = Planlayici(bilinmeyen=a.bilinmeyen)
    plan = PlanIsi(pl, kr, a.hedef, a.planla_sn)
    plan.start()
    iz, son_n, son_pos, t_imu, atlanan, sayac = [], 0, None, None, 0, 0
    sure = {"model": [], "kroki": [], "pano": []}
    yazici = None
    t_bas = t0 = time.monotonic()
    fps = 0.0
    try:
        while lf.alive and not _dur:
            if a.sure and time.monotonic() - t_bas >= a.sure:
                break
            frame, ts, n, pos = lf.get()
            if n == son_n:
                time.sleep(0.001)
                continue
            atlanan += n - son_n - 1 if son_n else 0
            son_n = n
            if pos is not None and son_pos is not None and pos < son_pos - 0.5:   # video başa sardı
                odo, kr = yeni_harita()
                plan.kr = kr
                iz, t_imu = [], None
                if tutum is not None:
                    tutum = Tutum(tutum.R)
            son_pos = pos
            t1 = time.perf_counter()
            m = sess.run(None, {giris: np.ascontiguousarray(frame.transpose(2, 0, 1)[None])})[0].reshape(H, W)
            t2 = time.perf_counter()
            if imu is not None:
                s = imu.for_media_time(pos if pos is not None else 0.0)
                bas_t = t_imu + 0.005 if t_imu is not None else s.t - 3.0
                tts = np.arange(bas_t, s.t + 1e-9, 0.005)
                for tt, acc in zip(tts, imu.accel_at(tts)):
                    tutum.guncelle(acc, tt)
                t_imu, g, t_odo, egim = s.t, tutum.g, s.t, tutum.egim
            else:
                g, t_odo, egim = g_sbt, ts, None
            gri = cv2.cvtColor(frame, cv2.COLOR_RGB2GRAY)
            poz = odo.guncelle(gri, m, g, t_odo)
            yerel = kb.izdusum(m, g)
            kr.isle(yerel, kb, poz)
            iz.append(poz)
            sinif = kr.siniflar()
            r, c, _ = kr.dunyadan(np.array([poz[:2]]))
            plan.ver(sinif, (int(r[0]), int(c[0])), float(poz[2]))
            t3 = time.perf_counter()
            sure["model"].append((t2 - t1) * 1000)
            sure["kroki"].append((t3 - t2) * 1000)
            ps = plan.al()
            if yayin or a.kayit:
                yasak = ps["yasak"] if ps["yasak"] is not None and ps["yasak"].shape == sinif.shape \
                    else np.zeros(sinif.shape, bool)
                bgr = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
                p = pano(bgr, m, yerel, kroki_ciz(kr, sinif, yasak, iz, poz, ps["yol"], ps["hedef"]),
                         [f"KROKI {fps:4.1f} FPS | model {sure['model'][-1]:4.1f} ms {etiket} | A* {ps['ms']:4.0f} ms",
                          f"oneri: {ps['oneri']}"], egim=egim)
                if yayin:
                    yayin.gonder(p)
                if a.kayit:
                    if yazici is None:
                        yazici = cv2.VideoWriter(a.kayit, cv2.VideoWriter_fourcc(*"mp4v"), 15, (p.shape[1], p.shape[0]))
                    yazici.write(p)
                sure["pano"].append((time.perf_counter() - t3) * 1000)
            sayac += 1
            now = time.monotonic()
            if now - t0 >= 1.0:
                fps = sayac / (now - t0)
                ort = {k: (np.mean(v) if v else 0.0) for k, v in sure.items()}
                print(f"t={now - t_bas:5.1f}s {fps:5.1f} FPS | model {ort['model']:5.1f} | kroki {ort['kroki']:5.1f}"
                      f" | pano {ort['pano']:5.1f} | A* {ps['ms']:5.1f} ms | atlanan {atlanan}"
                      f" | poz ({poz[0]:+.2f}, {poz[1]:+.2f}, {math.degrees(poz[2]):+.0f}°) | {ps['oneri']}", flush=True)
                sayac, t0 = 0, now
                sure = {k: [] for k in sure}
    finally:
        plan.calis = False
        lf.stop()
        if yayin:
            yayin.kapat()
        if yazici is not None:
            yazici.release()
        print(f"bitti: {son_n} kare, atlanan {atlanan}", flush=True)


if __name__ == "__main__":
    main()
