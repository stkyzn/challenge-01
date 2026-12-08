"""Tutum: IMU'dan kameranın eğimi (pitch) ve yuvarlanması (roll).

Canlı (asıl): kartın IMU'su. imu/imu-udp jiroskop + ivme + manyetometreyi Mahony AHRS ile birleştirip
dünya-aşağı yönünü verir (sources/imu.KartImu.asagi) → ayarla_asagi(). Filtre C tarafında; burada yalnız eksen dönüşü.
Geliştirme (kamera yokken): TUM accelerometer.txt (CsvImu). TUM'da jiroskop yok, bu yüzden yalnız ivme kolu:
alçak geçiren filtre (zaman sabiti tau) titreşimi bastırır → guncelle().

Çerçeveler:
  a_kamera = R_cam_imu @ a_imu   (config/kroki.yaml → imu_kalibrasyon; araclar/kamera_imu_kalib.py)
  Durgunken a_kamera dünya-AŞAĞI yönünü gösterir (kamera optik çerçevesi: x sağ, y görüntüde aşağı, z ileri).
  g = a_kamera / |a_kamera|: kamera çerçevesinde birim aşağı vektörü. geometry.py bunu kullanır.
"""
import math
from pathlib import Path

import numpy as np


def yukle_R_cam_kart_imu(config_yolu):
    """Kart IMU'su → kamera dönüşü (config → kart_imu; araclar/kart_imu_kalib.py). → (R, ölçüldü mü)."""
    import yaml
    c = yaml.safe_load(Path(config_yolu).read_text()).get("kart_imu", {})
    if "R_cam_imu" not in c:
        return np.eye(3), False
    return np.array(c["R_cam_imu"], dtype=np.float64), bool(c.get("olculdu", False))


def yukle_R_cam_imu(config_yolu, zemin_duzeltme=True):
    """IMU → kamera dönüşü. zemin_duzeltme: varsa config'teki IMU→zemin normali düzeltmesi de uygulanır
    (araclar/ipm_dogrula.py --duzeltme-yaz)."""
    import yaml
    c = yaml.safe_load(Path(config_yolu).read_text())
    R = np.array(c["imu_kalibrasyon"]["R_cam_imu"], dtype=np.float64)
    if zemin_duzeltme and "zemin_duzeltme" in c:
        R = np.array(c["zemin_duzeltme"]["R"], dtype=np.float64) @ R
    return R


class Tutum:
    def __init__(self, R_cam_imu, tau=1.0):  # tau 1 sn: araclar/ipm_dogrula.py taraması (olcumler.md)
        self.R = np.asarray(R_cam_imu, np.float64)
        self.tau = tau
        self.g = np.array([0.0, 1.0, 0.0])  # kamera düz: aşağı = +y
        self._a = None
        self._t = None

    def guncelle(self, a_imu, t):
        """Ham ivme (m/s², IMU ekseni) ve zaman (sn) → birim aşağı vektörü (kamera çerçevesi)."""
        a = self.R @ np.asarray(a_imu, np.float64)
        if self._a is None or t is None or self._t is None or t <= self._t:
            self._a = a
        else:
            k = 1.0 - math.exp(-(t - self._t) / self.tau)
            self._a = self._a + k * (a - self._a)
        self._t = t
        n = np.linalg.norm(self._a)
        if n > 1e-6:
            self.g = self._a / n
        return self.g

    def ayarla_asagi(self, asagi_imu):
        """AHRS'den gelen birim aşağı vektörü (IMU ekseni) → kamera çerçevesi. Filtre yok (AHRS'de yapıldı)."""
        g = self.R @ np.asarray(asagi_imu, np.float64)
        n = np.linalg.norm(g)
        if n > 1e-6:
            self.g = g / n
        return self.g

    @property
    def egim(self):
        """Kameranın ufkun altına bakma açısı (derece; + aşağı)."""
        return math.degrees(math.asin(float(np.clip(self.g[2], -1, 1))))

    @property
    def yuvarlanma(self):
        """Görüntü ekseni etrafında dönme (derece; 0 = ufuk yatay)."""
        return math.degrees(math.atan2(-self.g[0], self.g[1]))
