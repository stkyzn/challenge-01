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
import queue
import signal
import threading
import time
from pathlib import Path

import cv2
import numpy as np

from kroki.attitude import Tutum, yukle_R_cam_imu
from kroki.geometry import KusBakisi, K_olcekle
from kroki.kayit import Kayit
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


class ModelIsi(threading.Thread):
    """Segmentasyon ayrı iş parçacığında: ana döngü n. kareyi işlerken model n+1. kareyi çıkarır (TIDL C7x'te
    çalışırken onnxruntime GIL'i bırakır). Kuyruk 1 elemanlı: ana döngü yetişemezse model bekler, sonra en yeni kareyi alır."""

    def __init__(self, lf, sess, giris, H, W):
        super().__init__(daemon=True)
        self.lf, self.sess, self.giris, self.H, self.W = lf, sess, giris, H, W
        self.q = queue.Queue(maxsize=1)
        self.calis = True
        self.atlanan = self.son_n = 0

    def run(self):
        while self.calis and self.lf.alive:
            frame, ts, n, pos = self.lf.get()
            if n == self.son_n:
                time.sleep(0.001)
                continue
            self.atlanan += n - self.son_n - 1 if self.son_n else 0
            self.son_n = n
            t = time.perf_counter()
            m = self.sess.run(None, {self.giris: np.ascontiguousarray(frame.transpose(2, 0, 1)[None])})[0]
            ms = (time.perf_counter() - t) * 1000
            while self.calis:
                try:
                    self.q.put((frame, ts, n, pos, m.reshape(self.H, self.W), ms), timeout=0.1)
                    break
                except queue.Full:
                    pass
        self.calis = False


class PanoIsi(threading.Thread):
    """Görüntüleme (pano çizimi + MJPEG/kayıt) ayrı iş parçacığında ve en çok hz kez/sn: ana döngüyü bekletmez.
    Ayrı süreç (spawn) denendi, daha yavaş çıktı (8 Ara, olcumler.md): darboğaz GIL değil A53 çekirdekleri."""

    def __init__(self, yayin, kayit, hz):
        super().__init__(daemon=True)
        self.yayin, self.kayit, self.aralik = yayin, kayit, 1.0 / hz
        self.kilit = threading.Lock()
        self.girdi = None
        self.calis = True
        self.yazici = None
        self.ms = []
        self.parca = []          # (kroki_ciz, pano, yayın/JPEG) ms

    def zamani_mi(self, son):
        return time.monotonic() - son >= self.aralik

    def ver(self, **kw):
        with self.kilit:
            self.girdi = kw

    def run(self):
        while self.calis:
            t_bas = time.monotonic()
            with self.kilit:
                g, self.girdi = self.girdi, None
            if g is not None:
                t = time.perf_counter()
                bgr = cv2.cvtColor(g["frame"], cv2.COLOR_RGB2BGR)
                ki = kroki_ciz(g["kr"], g["sinif"], g["yasak"], g["iz"], g["poz"], g["yol"], g["hedef"])
                t_k = time.perf_counter()
                p = pano(bgr, g["m"], g["yerel"], ki, g["satirlar"], egim=g["egim"])
                t_p = time.perf_counter()
                if self.yayin:
                    self.yayin.gonder(p)
                if self.kayit:
                    if self.yazici is None:
                        self.yazici = Kayit(self.kayit, 1.0 / self.aralik)
                        print(f"kayıt: {self.kayit} ({self.yazici.tur})", flush=True)
                    self.yazici.yaz(p)
                t_y = time.perf_counter()
                self.ms.append((t_y - t) * 1000)
                self.parca.append(((t_k - t) * 1000, (t_p - t_k) * 1000, (t_y - t_p) * 1000))
            time.sleep(max(0.005, self.aralik - (time.monotonic() - t_bas)))
        if self.yazici is not None:
            self.yazici.kapat()

    def ortalama(self):
        ms, self.ms = self.ms, []
        return float(np.mean(ms)) if ms else 0.0

    def kapat(self):
        self.calis = False
        self.join(timeout=2)
        if self.yayin:
            self.yayin.kapat()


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
    ap.add_argument("--kroki-aralik", type=int, default=3,
                    help="izdüşüm + grid + plan girdisi her N karede bir (odometri her karede)")
    ap.add_argument("--pano-hz", type=float, default=8.0, help="görüntüleme/kayıt en çok kaç kez/sn çizilir")
    ap.add_argument("--akis", choices=("dof", "lk"), default="dof",
                    help="odometri akışı: dof = DMPAC-DOF donanımı (kartta gst kaynağıyla), lk = OpenCV (CPU)")
    ap.add_argument("--poz-kayit", default="", help="CSV: medya zamanı, x, y, yaw (ATE değerlendirmesi için)")
    ap.add_argument("--cv-is", type=int, default=-1,
                    help="OpenCV iç iş parçacığı sayısı (-1: OpenCV varsayılanı; A53'te diğer işlerle çakışabilir)")
    a = ap.parse_args()

    signal.signal(signal.SIGINT, _sinyal)
    if a.cv_is >= 0:
        cv2.setNumThreads(a.cv_is)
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

    src = open_source(a.source, size=(W, H), backend=a.backend, loop=a.loop, dof=a.akis == "dof")
    dof_var = bool(getattr(src, "dof", False))
    lf = LatestFrame(src)
    print(f"model {etiket} {W}x{H} | kaynak {a.source} ({src.backend}) | akış {'DOF' if dof_var else 'LK'}"
          f" | tutum {tur} | h {a.h} m"
          + (f" | yayın http://<kart-ip>:{a.yayin}/" if a.yayin else ""), flush=True)

    def yeni_harita():
        return ZeminOdometri(kb), Kroki()

    odo, kr = yeni_harita()
    pl = Planlayici(bilinmeyen=a.bilinmeyen)
    plan = PlanIsi(pl, kr, a.hedef, a.planla_sn)
    plan.start()
    model = ModelIsi(lf, sess, giris, H, W)
    model.start()
    gor = PanoIsi(Yayin(a.yayin) if a.yayin else None, a.kayit, a.pano_hz) if (a.yayin or a.kayit) else None
    if gor:
        gor.start()
    iz, son_pos, t_imu, sayac, k = [], None, None, 0, 0
    dof_eksik = 0
    poz_dosya = open(a.poz_kayit, "w") if a.poz_kayit else None
    if poz_dosya:
        poz_dosya.write("medya_t,x,y,yaw\n")
    yerel = sinif = None
    sure = {"model": [], "odo": [], "kroki": []}
    t_bas = t0 = time.monotonic()
    t_pano = 0.0
    son_pos_odo = None
    fps = 0.0
    son_n = 0
    try:
        while model.calis and not _dur:
            if a.sure and time.monotonic() - t_bas >= a.sure:
                break
            try:
                frame, ts, n, pos, m, ms_model = model.q.get(timeout=0.1)
            except queue.Empty:
                continue
            son_n = n
            if pos is not None and son_pos is not None and pos < son_pos - 0.5:   # video başa sardı
                son_pos_odo = None
                odo, kr = yeni_harita()
                plan.kr = kr
                iz, t_imu, k = [], None, 0
                if tutum is not None:
                    tutum = Tutum(tutum.R)
            son_pos = pos
            t2 = time.perf_counter()
            if imu is not None:
                s = imu.for_media_time(pos if pos is not None else 0.0)
                bas_t = t_imu + 0.005 if t_imu is not None else s.t - 3.0
                tts = np.arange(bas_t, s.t + 1e-9, 0.005)
                for tt, acc in zip(tts, imu.accel_at(tts)):
                    tutum.guncelle(acc, tt)
                t_imu, g, t_odo, egim = s.t, tutum.g, s.t, tutum.egim
                odo.sure["imu"].append((time.perf_counter() - t2) * 1000)
            else:
                g, t_odo, egim = g_sbt, ts, None
            if dof_var:
                akislar = []
                if son_pos_odo is not None and pos is not None:
                    akislar, tam = src.dof_araligi(son_pos_odo, pos)
                    if not tam:
                        dof_eksik += 1
                        akislar = []                 # eksik aralık: ölçüm yok, sabit hız (odometry)
                poz = odo.guncelle(None, m, g, t_odo, akislar=akislar)
            else:
                poz = odo.guncelle(cv2.cvtColor(frame, cv2.COLOR_RGB2GRAY), m, g, t_odo)
            son_pos_odo = pos
            iz.append(poz)
            if poz_dosya and pos is not None:
                poz_dosya.write(f"{pos:.6f},{poz[0]:.5f},{poz[1]:.5f},{poz[2]:.6f}\n")
            t3 = time.perf_counter()
            if k % a.kroki_aralik == 0 or sinif is None:
                yerel = kb.izdusum(m, g)
                kr.isle(yerel, kb, poz)
                sinif = kr.siniflar()
                r, c, _ = kr.dunyadan(np.array([poz[:2]]))
                plan.ver(sinif, (int(r[0]), int(c[0])), float(poz[2]))
                sure["kroki"].append((time.perf_counter() - t3) * 1000)
            k += 1
            sure["model"].append(ms_model)
            sure["odo"].append((t3 - t2) * 1000)
            ps = plan.al()
            if gor and gor.zamani_mi(t_pano):
                t_pano = time.monotonic()
                yasak = ps["yasak"] if ps["yasak"] is not None and ps["yasak"].shape == sinif.shape \
                    else np.zeros(sinif.shape, bool)
                gor.ver(frame=frame, m=m, yerel=yerel, kr=kr.geometri(), sinif=sinif, yasak=yasak, iz=list(iz), poz=poz,
                        yol=ps["yol"], hedef=ps["hedef"], egim=egim,
                        satirlar=[f"KROKI {fps:4.1f} FPS | model {ms_model:4.1f} ms {etiket} | A* {ps['ms']:4.0f} ms",
                                  f"oneri: {ps['oneri']}"])
            sayac += 1
            now = time.monotonic()
            if now - t0 >= 1.0:
                fps = sayac / (now - t0)
                ort = {kk: (np.mean(v) if v else 0.0) for kk, v in sure.items()}
                print(f"t={now - t_bas:5.1f}s {fps:5.1f} FPS | model {ort['model']:5.1f} | odo {ort['odo']:5.1f}"
                      f" | kroki {ort['kroki']:5.1f} | pano {gor.ortalama() if gor else 0.0:5.1f}"
                      f" | A* {ps['ms']:5.1f} ms | atlanan {model.atlanan}"
                      f" | poz ({poz[0]:+.2f}, {poz[1]:+.2f}, {math.degrees(poz[2]):+.0f}°) | {ps['oneri']}", flush=True)
                sayac, t0 = 0, now
                sure = {kk: [] for kk in sure}
    finally:
        plan.calis = False
        model.calis = False
        if gor:
            gor.kapat()
        lf.stop()
        if poz_dosya:
            poz_dosya.close()
        print(f"bitti: {son_n} kare, atlanan {model.atlanan}, köşe araması {odo.tespit}, "
              f"reddedilen adım {odo.reddedilen}, DOF eksik aralık {dof_eksik}", flush=True)
        if gor and gor.parca:
            kc, pn, jp = np.mean(gor.parca, axis=0)
            print(f"pano parçaları (ort. ms): kroki_ciz {kc:.1f}, pano {pn:.1f}, yayın(JPEG) {jp:.1f}, "
                  f"çizim sayısı {len(gor.parca)}", flush=True)
        print("odometri aşamaları (ort. ms; tespit yalnızca arama yapılan adımlarda): "
              + ", ".join(f"{k} {v:.1f}" for k, v in odo.ozet_sure().items()), flush=True)

if __name__ == "__main__":
    main()
