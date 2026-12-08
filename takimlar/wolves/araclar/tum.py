"""YALNIZCA GELİŞTİRME VE ÖLÇÜM: TUM RGB-D veri seti yardımcıları (canlı sistemin parçası değil).

Kamera düzeneği yokken uygulama ve ölçüm araçları TUM Freiburg 2 Pioneer kayıtlarıyla çalıştırıldı; TUM'da
hareket yakalama (gerçek konum) ve Kinect derinliği olduğu için odometri ve kuş bakışı doğruluğu buradan ölçüldü.
  K_TUM      TUM ROS varsayılan iç parametreleri (640x480)
  CsvImu     dizinin accelerometer.txt kaydını video karelerine hizalar
  TumEgim    CsvImu + Tutum: kroki.app'e harici eğim kaynağı (araclar/app_tum.py)

Hizalama (medya zamanı ivmeölçer zamanına DOĞRUDAN eşlenmez; Kinect kare düşürdüğü için kayardı):
    1. kare no  = PTS'e en yakın (rgb.txt[i] - rgb.txt[0]) satırı. Video araclar/tum_vfr_mp4.py ile
       gerçek damgalarla VFR üretilir: kare i = rgb.txt satırı i, PTS[i] = t[i] - t[0]. Sabit FPS varsayılmaz.
    2. gerçek zaman = rgb.txt'nin o satırındaki damga
    3. ivme = accelerometer.txt'den o zamana lineer interpolasyon

accelerometer.txt hakkında doğrulananlar (ayrıntı: docs/olcumler.md):
  - Biçim: "timestamp ax ay az". Birim m/s² (sensor_msgs/Imu); hız ve eksenler TUM'da belgelenmemiş
    (ölçülen: değerler ~200 Hz). Durgun vektör kamera optik çerçevesinin +y'si yönünde; jiroskop yok.
"""
import sys
import warnings
from dataclasses import dataclass
from pathlib import Path

import numpy as np

KOK = Path(__file__).resolve().parents[1]
if str(KOK / "src") not in sys.path:
    sys.path.insert(0, str(KOK / "src"))
from kroki.attitude import Tutum, yukle_R_cam_imu  # noqa: E402

K_TUM = np.array([[525.0, 0, 319.5], [0, 525.0, 239.5], [0, 0, 1]])   # ROS varsayılanı, 640x480
TUM_BOYUT = (640, 480)


@dataclass
class ImuSample:
    t: float                      # TUM zaman damgası (sn, Unix)
    accel: np.ndarray             # (3,) ax, ay, az [m/s²], ham sensör ekseni
    gyro: np.ndarray | None = None  # TUM kaydında jiroskop yok
    frame: int = -1               # hizalandığı video karesi
    gap: float = 0.0              # en yakın IMU örneğine uzaklık (sn); hizalama kalitesi
    pts_err: float = 0.0          # |PTS - (t[i] - t[0])| (sn); büyükse yanlış video (ör. eski 30 FPS mp4)


def _load_tum(path, ncols):
    """TUM metin biçimi: '#' yorum satırları, boşlukla ayrılmış sütunlar."""
    rows = []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if line and not line.startswith("#"):
                rows.append(line.split()[:ncols])
    return rows


class CsvImu:
    """Kayıttan IMU: dizin içinde accelerometer.txt ve rgb.txt (TUM biçimi) bekler."""

    def __init__(self, tum_dir):
        d = Path(tum_dir)
        acc = np.array(_load_tum(d / "accelerometer.txt", 4), dtype=np.float64)
        if acc.ndim != 2 or acc.shape[1] != 4 or len(acc) < 2:
            raise ValueError(f"accelerometer.txt okunamadı: {d}")
        acc = acc[np.argsort(acc[:, 0], kind="stable")]
        self.t, self.a = acc[:, 0].copy(), acc[:, 1:4].copy()
        self._sutun = [np.ascontiguousarray(self.a[:, k]) for k in range(3)]  # interp her çağrıda kopyalamasın
        self.frame_t = np.array([float(r[0]) for r in _load_tum(d / "rgb.txt", 1)])
        if len(self.frame_t) == 0:
            raise ValueError(f"rgb.txt boş: {d}")
        self.frame_rel = self.frame_t - self.frame_t[0]  # beklenen PTS'ler
        # bundan büyük PTS farkı komşu kareye karışır: en kısa kare aralığının yarısı
        self.pts_tol = float(np.diff(self.frame_t).min()) / 2 if self.n_frames > 1 else np.inf
        self._uyarildi = False

    @property
    def n_frames(self):
        return len(self.frame_t)

    def frame_of(self, media_t):
        """Video PTS'i (sn) -> (kare no, |PTS - beklenen| sn): en yakın rgb.txt satırı."""
        j = int(np.searchsorted(self.frame_rel, media_t))
        cand = [k for k in (j - 1, j) if 0 <= k < self.n_frames]
        i = min(cand, key=lambda k: abs(self.frame_rel[k] - media_t))
        err = abs(self.frame_rel[i] - media_t)
        if err > self.pts_tol and not self._uyarildi:
            warnings.warn(f"PTS {media_t:.3f} s hiçbir rgb.txt karesine uymuyor (fark {err * 1000:.1f} ms); "
                          "video araclar/tum_vfr_mp4.py ile üretilmemiş olabilir")
            self._uyarildi = True
        return i, err

    def accel_at(self, stamp):
        """Gerçek (TUM) zamandaki ivme, m/s²: accelerometer.txt'den lineer interpolasyon.
        stamp sayıysa (3,), diziyse (n, 3) döner (kare başına tek çağrı: kartta adım başına çağrı ~1,4 ms)."""
        return np.stack([np.interp(stamp, self.t, c) for c in self._sutun], axis=-1)

    def for_frame(self, i, pts_err=0.0):
        i = min(max(int(i), 0), self.n_frames - 1)
        stamp = self.frame_t[i]
        j = np.searchsorted(self.t, stamp)
        gap = min(abs(self.t[k] - stamp) for k in (j - 1, j) if 0 <= k < len(self.t))
        return ImuSample(t=stamp, accel=self.accel_at(stamp), frame=i, gap=float(gap), pts_err=float(pts_err))

    def for_media_time(self, media_t):
        """LatestFrame.get()[3] ile çağrılır."""
        i, err = self.frame_of(media_t)
        return self.for_frame(i, err)


class TumEgim:
    """kroki.app için eğim kaynağı (KartEgim ile aynı arayüz): TUM ivmesi, video medya zamanına hizalı.
    Jiroskop yok → dyaw None (dönüş görüntüden)."""
    ad = "tum"

    def __init__(self, tum_dir):
        self.imu = CsvImu(Path(tum_dir).expanduser())
        self.R = yukle_R_cam_imu(KOK / "config" / "kroki.yaml")
        self.sifirla()

    def sifirla(self):
        self.tutum, self.t_imu = Tutum(self.R), None

    def oku(self, ts, pos):
        s = self.imu.for_media_time(pos if pos is not None else 0.0)
        bas_t = self.t_imu + 0.005 if self.t_imu is not None else s.t - 3.0
        tts = np.arange(bas_t, s.t + 1e-9, 0.005)
        for tt, acc in zip(tts, self.imu.accel_at(tts)):
            self.tutum.guncelle(acc, tt)
        self.t_imu = s.t
        return self.tutum.g, s.t, self.tutum.egim, None

    def kapat(self):
        pass
