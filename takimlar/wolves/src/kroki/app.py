"""KROKİ ana uygulaması: canlı kaynak → zemin modeli (TIDL) → tutum → kuş bakışı → odometri → kroki → A* → pano.

İş parçacıkları (docs/KROKI_TALIMATLAR.md bölüm 8):
  - görüntü: LatestFrame (yalnızca en son kare; birikme yok)
  - ana döngü: model + tutum + IPM + odometri + kroki güncelleme + pano
  - planlayıcı: kroki anlık görüntüsü üzerinde A* (C çekirdeği ctypes ile GIL'i bırakır), ~planla_sn'de bir
Eğim kaynağı (--imu):
  kart[:port]          kartın IMU'su (imu/imu-udp → UDP 127.0.0.1:5005); eğim + (--jiro 1) odometri dönüşü
  sabit:<eğim>,<yuv>   sabit eğim/yuvarlanma (derece), IMU'suz deneme
Kamera iç parametreleri: config/kroki.yaml → kamera.
(Geliştirmede kayıtlı TUM verisiyle çalıştırma: araclar/app_tum.py; canlı sistemin parçası değil.)
Görüntüleme: --yayin PORT (MJPEG, PC tarayıcısı http://192.168.7.2:PORT/), --kayit DOSYA, yoksa yalnızca terminal.

Kartta (root + source /opt/t3-edgeai-env, takım klasöründe; önce: imu/imu-udp --udp 127.0.0.1 &):
  PYTHONPATH=src python3 -m kroki.app --source v4l2:/dev/videoN --imu kart --kayit pano.mp4
"""
import argparse
import math
import queue
import signal
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

from kroki.attitude import Tutum, yukle_R_cam_kart_imu
from kroki.geometry import KusBakisi, K_olcekle
from kroki.kayit import Kayit
from kroki.occupancy import Kroki
from kroki.odometry import ZeminOdometri
from kroki.planner import Planlayici, yon_onerisi
from kroki.sources.video import LatestFrame, open_source
from kroki.tools.canli import Yayin, oturum
from kroki.viz import kroki_ciz, pano

KOK = Path(__file__).resolve().parents[2]
_dur = False


def kamera_yukle(config_yolu):
    """config → kamera: (K 3x3, (genişlik, yükseklik), ölçüldü mü)."""
    import yaml
    c = yaml.safe_load(Path(config_yolu).read_text())["kamera"]
    return np.array(c["K"], dtype=np.float64), tuple(c["boyut"]), bool(c.get("olculdu", False))


class KartEgim:
    """Kartın IMU'su: eğim (aşağı vektörü) ve jiroskoplu dönüş, kare çekildiği andaki IMU örneğinden."""
    ad = "kart"

    def __init__(self, port=5005, jiro=True):
        from kroki.sources.imu import KartImu
        R, olculdu = yukle_R_cam_kart_imu(KOK / "config" / "kroki.yaml")
        if not olculdu:
            print("UYARI: kart IMU'su–kamera dönüşü ölçülmemiş (config/kroki.yaml → kart_imu); "
                  "araclar/kart_imu_kalib.py ile ölçün. Eğim yanlış olabilir.", flush=True)
        self.imu = KartImu(port)
        self.imu.bekle()
        self.R, self.jiro = R, jiro
        self.sifirla()

    def sifirla(self):
        self.tutum, self.son_baslik, self._n = Tutum(self.R), None, 0

    def oku(self, ts, pos):
        self._n += 1
        if self.imu.yas() > 0.5 and self._n % 30 == 0:
            print(f"UYARI: kart IMU'su {self.imu.yas():.1f} sn'dir veri göndermiyor (imu-udp durdu mu?)", flush=True)
        g = self.tutum.ayarla_asagi(self.imu.asagi(ts))
        dyaw = None
        if self.jiro:
            b = self.imu.baslik(self.R, ts)
            dyaw = 0.0 if self.son_baslik is None else math.remainder(b - self.son_baslik, 2 * math.pi)
            self.son_baslik = b
        return g, ts, self.tutum.egim, dyaw

    def kapat(self):
        self.imu.kapat()


class SabitEgim:
    ad = "sabit"

    def __init__(self, egim, yuv):
        self.g = g_sabit(egim, yuv)

    def sifirla(self):
        pass

    def oku(self, ts, pos):
        return self.g, ts, None, None

    def kapat(self):
        pass


def _sinyal(_s, _f):
    global _dur
    _dur = True


class _GuvenliCikis:
    """stdout/stderr sarmalayıcısı: izleyen bağlantı (ssh borusu) koparsa yazma hata vermez, program durma bayrağını
    kaldırır ve düzgün kapanır. 14 Ara: terminal kapanınca print BrokenPipeError attı, kapanış TIOVX'i beklerken
    kilitlendi (süreç SIGINT'e yanıt vermedi, remoteproc açık kaldı)."""

    def __init__(self, akis):
        self.akis, self.kopuk = akis, False

    def write(self, s):
        if not self.kopuk:
            try:
                return self.akis.write(s)
            except (BrokenPipeError, OSError):
                self._koptu()
        return len(s)

    def flush(self):
        if not self.kopuk:
            try:
                self.akis.flush()
            except (BrokenPipeError, OSError):
                self._koptu()

    def _koptu(self):
        global _dur
        self.kopuk, _dur = True, True

    def __getattr__(self, ad):
        return getattr(self.akis, ad)


class SistemOlcer:
    """Kartın genel durumu (saniyede bir): ARM CPU kullanımı %, en sıcak bölge °C, kullanılan bellek MB."""

    def __init__(self):
        self._onceki = self._cpu()

    @staticmethod
    def _cpu():
        try:
            v = [int(x) for x in open("/proc/stat").readline().split()[1:]]
            return sum(v), v[3] + v[4]          # toplam, boşta (idle + iowait)
        except (OSError, ValueError, IndexError):
            return None

    def olc(self):
        d = {}
        simdi = self._cpu()
        if simdi and self._onceki and simdi[0] > self._onceki[0]:
            dt, db = simdi[0] - self._onceki[0], simdi[1] - self._onceki[1]
            d["cpu_yuzde"] = round(100.0 * (1 - db / dt), 1)
        self._onceki = simdi
        sic = []
        for z in Path("/sys/class/thermal").glob("thermal_zone*/temp"):
            try:
                sic.append(int(z.read_text()) / 1000.0)
            except (OSError, ValueError):
                pass
        if sic:
            d["sicaklik_c"] = round(max(sic), 1)
        try:
            m = dict(l.split(":", 1) for l in open("/proc/meminfo"))
            d["bellek_mb"] = round((int(m["MemTotal"].split()[0]) - int(m["MemAvailable"].split()[0])) / 1024)
        except (OSError, KeyError, ValueError):
            pass
        return d


def _goreli(p0, p):
    """p'nin p0 çerçevesindeki pozu (x, y, yaw)."""
    c, s = math.cos(p0[2]), math.sin(p0[2])
    dx, dy = p[0] - p0[0], p[1] - p0[1]
    return np.array([c * dx + s * dy, -s * dx + c * dy, math.remainder(p[2] - p0[2], 2 * math.pi)])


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
        self.sonuc = {"yol": None, "hedef": None, "oneri": "", "yasak": None, "ms": 0.0, "yol_xy": None}
        self.calis = True
        self.hedef_xy = None                  # --hedef nokta: dışarıdan (simülasyon) verilen hedef, metre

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
            kr, hxy = self.kr, self.hedef_xy
            if self.mod == "baslangic":
                r, c, _ = kr.dunyadan(np.zeros((1, 2)))
                hedef = (int(r[0]), int(c[0]))
            elif self.mod == "nokta":
                hedef = None
                if hxy is not None:
                    r, c, ok = kr.dunyadan(np.array([hxy]))
                    hedef = (int(r[0]), int(c[0])) if ok[0] else None
            else:
                hedef = self.pl.kesif_hedefi(sinif, bas, yaw)
            vardi = hedef is not None and math.dist(bas, hedef) * kr.s < 0.3
            yol = self.pl.planla(sinif, bas, hedef) if hedef is not None and not vardi else None
            if yol and (len(yol) - 1) * kr.s < 0.3:   # hedef engelliydi, en yakın serbest noktaya varıldı
                yol, vardi = None, True
            _, yasak, _ = self.pl.maliyet(sinif)
            if vardi:
                oneri = "hedefe varildi"
            elif yol:
                oneri = yon_onerisi(yol, yaw, kr.s)[0]
            elif self.mod == "nokta" and hxy is None:
                oneri = "hedef bekleniyor"
            else:
                oneri = "yol bulunamadi: etrafa bakmak icin yerinde don"
            yol_xy = None
            if yol:
                rc = np.array(yol)
                yol_xy = np.round(kr.hucre_merkezi(rc[:, 0], rc[:, 1]), 3).tolist()
            with self.kilit:
                self.sonuc = {"yol": yol, "hedef": hedef, "oneri": oneri, "yasak": yasak,
                              "ms": (time.perf_counter() - t0) * 1000, "yol_xy": yol_xy}
            time.sleep(self.aralik)

    def al(self):
        with self.kilit:
            return dict(self.sonuc)


class ModelIsi(threading.Thread):
    """Segmentasyon ayrı iş parçacığında: ana döngü n. kareyi işlerken model n+1. kareyi çıkarır (TIDL C7x'te
    çalışırken onnxruntime GIL'i bırakır). Kuyruk 1 elemanlı: ana döngü yetişemezse model bekler, sonra en yeni kareyi alır."""

    def __init__(self, lf, sess, giris, H, W, ogren=None):
        super().__init__(daemon=True)
        self.lf, self.sess, self.giris, self.H, self.W = lf, sess, giris, H, W
        self.ogren = ogren                   # CanliOgrenme: model çalışma anında ağırlık alan başlıkla (C7x) koşar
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
            x = np.ascontiguousarray(frame.transpose(2, 0, 1)[None])
            ek = None
            if self.ogren is None:
                m = self.sess.run(None, {self.giris: x})[0]
            else:                            # uyarlanan başlık: w, b MCU R5F'in son öğrendiği ağırlık
                wb = self.ogren.agirlik()
                _, fark, Fh, L = self.sess.run(None, {self.giris: x, "w": wb[:304].reshape(1, 304, 1, 1),
                                                      "b": np.full((1, 1, 1, 1), wb[304], np.float32)})
                m = (cv2.resize(fark[0, 0], (self.W, self.H), interpolation=cv2.INTER_LINEAR) > 0).astype(np.uint8)
                ek = (Fh[0], L[0, 1] - L[0, 0])      # 2x2 havuzlu özellik, orijinal başlığın logit farkı
            ms = (time.perf_counter() - t) * 1000
            while self.calis:
                try:
                    self.q.put((frame, ts, n, pos, m.reshape(self.H, self.W), ms, ek), timeout=0.1)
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
                        print(f"kayıt: {self.yazici.yol} ({self.yazici.tur})", flush=True)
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
        self.join(timeout=5 if self.kayit else 2)   # kayıtta Kayit.kapat (EOS bekleme ≤ 2 sn) bitsin
        if self.is_alive():
            print("UYARI: pano iş parçacığı kapanmadı; kayıt eksik olabilir", flush=True)
        if self.yayin:
            self.yayin.kapat()


def main(argv=None, egim_kaynagi=None, kamera=None, kaynak=None):
    """egim_kaynagi / kamera / kaynak: geliştirme sarmalayıcıları için (araclar/app_tum.py, araclar/app_sim.py);
    verilmezse --imu, config ve --source. Eğim kaynağında gercek_poz(ts, pos) varsa (simülasyon) odometri hatası
    ölçülür; --poz gercek ile kroki odometri yerine bu pozla kurulur (A*'ı odometriden bağımsız denemek için)."""
    ap = argparse.ArgumentParser()
    ap.add_argument("--source", required=True, help="file:… | v4l2:/dev/videoN | url:…")
    ap.add_argument("--backend", default="auto", choices=("auto", "gst", "cv"))
    ap.add_argument("--loop", action="store_true")
    ap.add_argument("--onnx", default=str(KOK / "model" / "kroki_seg.onnx"))
    ap.add_argument("--artifacts", default=str(KOK / "model" / "artifacts"))
    ap.add_argument("--cpu", action="store_true", help="TIDL yerine yalnızca CPU (PC'de)")
    ap.add_argument("--ogren", choices=("yok", "r5f", "py"), default="yok",
                    help="çalışırken öğrenen başlık: r5f = öğrenme MCU R5F firmware'inde (mcu/r5f_imu, r5f.sh yukle), "
                         "py = aynı kural Python'da; model kroki_seg_ogren + artifacts_ogren2 (C7x, ağırlık girdisi)")
    ap.add_argument("--ogren-aralik", type=float, default=0.5, help="iki öğrenme adımı arası en az sn")
    ap.add_argument("--imu", required=egim_kaynagi is None, help="kart[:port] | sabit:<eğim>,<yuvarlanma>")
    ap.add_argument("--h", type=float, default=0.60, help="kamera yüksekliği (m)")
    ap.add_argument("--hedef", choices=("baslangic", "kesif", "nokta"), default="baslangic",
                    help="nokta: hedef --yayin API'siyle verilir (/hedef?x=..&y=.., metre)")
    ap.add_argument("--poz", choices=("odo", "gercek"), default="odo",
                    help="gercek: yalnızca gercek_poz sağlayan eğim kaynağıyla (simülasyon)")
    ap.add_argument("--bilinmeyen", choices=("pahali", "yasak"), default="pahali")
    ap.add_argument("--planla-sn", type=float, default=0.3)
    ap.add_argument("--yayin", type=int, default=0)
    ap.add_argument("--kayit", default="")
    ap.add_argument("--sure", type=float, default=0.0)
    ap.add_argument("--kroki-aralik", type=int, default=3,
                    help="izdüşüm + grid + plan girdisi her N karede bir (odometri her karede)")
    ap.add_argument("--pano-hz", type=float, default=8.0, help="görüntüleme/kayıt en çok kaç kez/sn çizilir")
    ap.add_argument("--jiro", type=int, choices=(0, 1), default=1,
                    help="--imu kart ile: odometri dönüşünü jiroskoptan (AHRS) al (1) ya da görüntüden kestir (0)")
    ap.add_argument("--akis", choices=("dof", "lk"), default="dof",
                    help="odometri akışı: dof = DMPAC-DOF donanımı (kartta gst kaynağıyla), lk = OpenCV (CPU)")
    ap.add_argument("--poz-kayit", default="", help="CSV: medya zamanı, x, y, yaw (ATE değerlendirmesi için)")
    ap.add_argument("--cv-is", type=int, default=-1,
                    help="OpenCV iç iş parçacığı sayısı (-1: OpenCV varsayılanı; A53'te diğer işlerle çakışabilir)")
    a = ap.parse_args(argv)

    signal.signal(signal.SIGINT, _sinyal)
    if a.cv_is >= 0:
        cv2.setNumThreads(a.cv_is)
    signal.signal(signal.SIGTERM, _sinyal)
    signal.signal(signal.SIGHUP, _sinyal)    # terminal/ssh kapandı: varsayılan (anında ölüm) yerine düzgün kapanış
    sys.stdout, sys.stderr = _GuvenliCikis(sys.stdout), _GuvenliCikis(sys.stderr)
    ogren = None
    if a.ogren != "yok":
        from kroki.ogrenen import CanliOgrenme
        if a.onnx == str(KOK / "model" / "kroki_seg.onnx"):
            a.onnx = str(KOK / "model" / "kroki_seg_ogren.onnx")
        if a.artifacts == str(KOK / "model" / "artifacts"):
            a.artifacts = str(KOK / "model" / "artifacts_ogren2")
        ogren = CanliOgrenme(np.load(KOK / "araclar" / "ogrenen" / "bas0.npy"), arka=a.ogren, en_az_aralik=a.ogren_aralik)
    sess = oturum(a.onnx, a.artifacts, a.cpu)
    giris = sess.get_inputs()[0].name
    H, W = sess.get_inputs()[0].shape[2:]
    etiket = "TIDL" if sess.get_providers()[0].startswith("TIDL") else "CPU"
    if kamera is None:
        K, boyut, olculdu = kamera_yukle(KOK / "config" / "kroki.yaml")
        if not olculdu:
            print("UYARI: kamera iç parametreleri ölçülmemiş (config/kroki.yaml → kamera); mesafeler yaklaşık.", flush=True)
    else:
        K, boyut = kamera
    kb = KusBakisi(K_olcekle(K, boyut, (W, H)), a.h)

    egk = egim_kaynagi
    if egk is None:
        tur, _, arg = a.imu.partition(":")
        if tur == "kart":
            egk = KartEgim(int(arg) if arg else 5005, jiro=bool(a.jiro))
        elif tur == "sabit":
            egk = SabitEgim(*map(float, arg.split(",")))
        else:
            raise SystemExit(f"bilinmeyen --imu: {a.imu}")
    tur = egk.ad

    if a.poz == "gercek" and not hasattr(egk, "gercek_poz"):
        raise SystemExit("--poz gercek yalnızca gerçek poz veren kaynakla (araclar/app_sim.py)")
    src = kaynak if kaynak is not None else open_source(a.source, size=(W, H), backend=a.backend, loop=a.loop,
                                                        dof=a.akis == "dof")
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
    model = ModelIsi(lf, sess, giris, H, W, ogren=ogren)
    model.start()
    durum = {"mod": a.hedef, "model_turu": etiket, "poz_turu": a.poz}
    istek = {}

    def api_hedef(q):
        if "temizle" in q:
            plan.hedef_xy = None
        else:
            plan.hedef_xy = (float(q["x"]), float(q["y"]))
            plan.mod = "nokta"
        durum.update(hedef=plan.hedef_xy, mod=plan.mod)
        return {"tamam": True, "hedef": plan.hedef_xy}

    def api_mod(q):
        if q.get("hedef") not in ("baslangic", "kesif", "nokta"):
            raise ValueError("hedef: baslangic | kesif | nokta")
        plan.mod = durum["mod"] = q["hedef"]
        return {"tamam": True, "mod": plan.mod}

    def api_sifirla(q):
        istek["sifirla"] = True
        return {"tamam": True}

    def api_poz(q):
        if q.get("tur") not in ("odo", "gercek") or (q["tur"] == "gercek" and not hasattr(egk, "gercek_poz")):
            raise ValueError("tur: odo | gercek (gercek yalnızca simülasyonda)")
        if q["tur"] != ayar["poz"]:
            ayar["poz"] = q["tur"]
            istek["sifirla"] = True              # kroki çerçevesi değişiyor: baştan kur
        return {"tamam": True, "poz": ayar["poz"]}

    ayar = {"poz": a.poz}
    api = {"/durum": lambda q: dict(durum), "/hedef": api_hedef, "/mod": api_mod, "/sifirla": api_sifirla, "/poz": api_poz,
           "_dur": lambda: _dur}
    gor = PanoIsi(Yayin(a.yayin, api) if a.yayin else None, a.kayit, a.pano_hz) if (a.yayin or a.kayit) else None
    olcer = SistemOlcer()
    gercek0 = None
    if gor:
        gor.start()
    iz, son_pos, sayac, k = [], None, 0, 0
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
                frame, ts, n, pos, m, ms_model, ozellik = model.q.get(timeout=0.1)
            except queue.Empty:
                continue
            son_n = n
            geri = pos is not None and son_pos is not None and pos < son_pos - 0.5   # video başa sardı
            if geri or istek.pop("sifirla", False):
                son_pos_odo = None
                odo, kr = yeni_harita()
                plan.kr, plan.hedef_xy = kr, None
                iz, k = [], 0
                egk.sifirla()
                gercek0 = None
            son_pos = pos
            t2 = time.perf_counter()
            g, t_odo, egim, dyaw = egk.oku(ts, pos)
            odo.sure["imu"].append((time.perf_counter() - t2) * 1000)
            if dof_var:
                akislar = []
                if son_pos_odo is not None and pos is not None:
                    akislar, tam = src.dof_araligi(son_pos_odo, pos)
                    if not tam:
                        dof_eksik += 1
                        akislar = []                 # eksik aralık: ölçüm yok, sabit hız (odometry)
                poz = odo.guncelle(None, m, g, t_odo, akislar=akislar, dyaw=dyaw)
                if ogren is not None and ozellik is not None and akislar and ogren.hazir_mi():
                    from kroki.ogrenen import dof_hucre_akisi
                    ogren.ver(ozellik[0], dof_hucre_akisi(akislar, W, H), d0=ozellik[1])   # DMPAC-DOF → sahte etiket → R5F
            else:
                gri = cv2.cvtColor(frame, cv2.COLOR_RGB2GRAY)
                poz = odo.guncelle(gri, m, g, t_odo, dyaw=dyaw)
                if ogren is not None and ozellik is not None:
                    ogren.ver(ozellik[0], None, gri, d0=ozellik[1])            # DOF yok (PC): akış iş parçacığında DIS
            son_pos_odo = pos
            poz_odo, odo_hata = poz, None
            if hasattr(egk, "gercek_poz"):
                gp = egk.gercek_poz(ts, pos)
                if gp is not None:
                    gp = np.asarray(gp, np.float64)
                    gercek0 = gp if gercek0 is None else gercek0
                    rel = _goreli(gercek0, gp)
                    odo_hata = (float(np.hypot(*(poz_odo[:2] - rel[:2]))),
                                math.degrees(abs(math.remainder(poz_odo[2] - rel[2], 2 * math.pi))))
                    if ayar["poz"] == "gercek":
                        poz = gp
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
            durum.update(sira=pos, poz=[round(float(v), 4) for v in poz], poz_odo=[round(float(v), 4) for v in poz_odo],
                         oneri=ps["oneri"], yol=ps["yol_xy"], hedef=plan.hedef_xy, mod=plan.mod, a_yildiz_ms=round(ps["ms"], 1),
                         zemin_orani=round(float((m == 1).mean()), 3), poz_turu=ayar["poz"],
                         baslangic=None if gercek0 is None else [round(float(v), 4) for v in gercek0])
            if odo_hata is not None:
                durum.update(odo_hata_m=round(odo_hata[0], 3), odo_hata_derece=round(odo_hata[1], 1))
            if gor and gor.zamani_mi(t_pano):
                t_pano = time.monotonic()
                yasak = ps["yasak"] if ps["yasak"] is not None and ps["yasak"].shape == sinif.shape \
                    else np.zeros(sinif.shape, bool)
                gor.ver(frame=frame, m=m, yerel=yerel, kr=kr.geometri(), sinif=sinif, yasak=yasak, iz=list(iz), poz=poz,
                        yol=ps["yol"], hedef=ps["hedef"], egim=egim,
                        satirlar=[f"KROKI {fps:4.1f} FPS | model {ms_model:4.1f} ms {etiket} | A* {ps['ms']:4.0f} ms",
                                  f"oneri: {ps['oneri']}"]
                        + ([f"ogrenen bas ({'MCU R5F' if a.ogren == 'r5f' else 'Python'}): "
                            f"{ogren.guncelleme} guncelleme, kayma {ogren.og.son.get('kayma', 0.0):.4f}"] if ogren else []))
            sayac += 1
            now = time.monotonic()
            if now - t0 >= 1.0:
                fps = sayac / (now - t0)
                ort = {kk: (np.mean(v) if v else 0.0) for kk, v in sure.items()}
                durum.update(fps=round(fps, 1), model_ms=round(float(ort["model"]), 1), odo_ms=round(float(ort["odo"]), 1),
                             kroki_ms=round(float(ort["kroki"]), 1), atlanan=model.atlanan, kare=son_n,
                             reddedilen=odo.reddedilen, **olcer.olc())
                pano_ms = gor.ortalama() if gor else 0.0
                durum["pano_ms"] = round(pano_ms, 1)
                print(f"t={now - t_bas:5.1f}s {fps:5.1f} FPS | model {ort['model']:5.1f} | odo {ort['odo']:5.1f}"
                      f" | kroki {ort['kroki']:5.1f} | pano {pano_ms:5.1f}"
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
        egk.kapat()
        if poz_dosya:
            poz_dosya.close()
        print(f"bitti: {son_n} kare, atlanan {model.atlanan}, köşe araması {odo.tespit}, "
              f"reddedilen adım {odo.reddedilen}, DOF eksik aralık {dof_eksik}", flush=True)
        if ogren is not None:
            print(ogren.ozet(), flush=True)
            ogren.kapat()
        if gor and gor.parca:
            kc, pn, jp = np.mean(gor.parca, axis=0)
            print(f"pano parçaları (ort. ms): kroki_ciz {kc:.1f}, pano {pn:.1f}, yayın(JPEG) {jp:.1f}, "
                  f"çizim sayısı {len(gor.parca)}", flush=True)
        print("odometri aşamaları (ort. ms; tespit yalnızca arama yapılan adımlarda): "
              + ", ".join(f"{k} {v:.1f}" for k, v in odo.ozet_sure().items()), flush=True)

if __name__ == "__main__":
    main()
