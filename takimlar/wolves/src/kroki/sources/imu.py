"""IMU girişi. CsvImu: TUM RGB-D dizisinin accelerometer.txt kaydını video karelerine hizalar.

Karar (1 Ara): eğim düzeltmesi kartın IMU'sundan değil, TUM kaydından yapılır.

Hizalama (medya zamanı ivmeölçer zamanına DOĞRUDAN eşlenmez; Kinect kare düşürdüğü için kayardı):
    1. kare no  = PTS'e en yakın (rgb.txt[i] - rgb.txt[0]) satırı. Video araclar/tum_vfr_mp4.py ile
       gerçek damgalarla VFR üretilir: kare i = rgb.txt satırı i, PTS[i] = t[i] - t[0]. Sabit FPS varsayılmaz.
    2. gerçek zaman = rgb.txt'nin o satırındaki damga
    3. ivme = accelerometer.txt'den o zamana lineer interpolasyon

accelerometer.txt hakkında doğrulananlar (ayrıntı: docs/olcumler.md):
  - Biçim: "timestamp ax ay az" (dosya başlığı). TUM file_formats sayfası bu dosyanın birimini, hızını,
    eksenlerini YAZMIYOR; yalnızca bag'deki "/imu (sensor_msgs/Imu) ... accelerometer data from the Kinect".
  - Birim: m/s² (sensor_msgs/Imu.msg: "Accelerations should be in m/s^2"); veride |a| medyan 9,49.
  - Hız: belgelenmemiş. Ölçülen: satırlar ~492 Hz, değerler ~200 Hz'de değişiyor (tekrarlı satırlar), adım 0,048 m/s².
  - Eksenler: belgelenmemiş (bag'in header.frame_id'si txt'ye aktarılmamış). Veride durgun vektör kamera
    optik çerçevesinin +y'si (görüntüde aşağı) yönünde, groundtruth'taki dünya-aşağı ile ~15° fark var.
    x/z işaretleri bu diziden belirlenemedi. İvme ham haliyle döner; eksen eşlemesi tutum aşamasında yapılır.
"""
import warnings
from dataclasses import dataclass
from pathlib import Path

import numpy as np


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
