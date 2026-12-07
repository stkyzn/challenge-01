"""Tutum: ivmeölçerden kameranın eğimi (pitch) ve yuvarlanması (roll).

Karar (1 Ara): eğim TUM accelerometer.txt kaydından (CsvImu). TUM'da jiroskop yok, bu yüzden tamamlayıcı
filtrenin yalnızca ivme kolu var: alçak geçiren filtre (zaman sabiti tau) titreşimi bastırır.
Jiroskop eklenirse (kart IMU'su) KROKI_TALIMATLAR.md bölüm 3'teki tamamlayıcı filtre buraya eklenir.

Çerçeveler:
  a_kamera = R_cam_imu @ a_imu   (config/kroki.yaml → imu_kalibrasyon; araclar/kamera_imu_kalib.py)
  Durgunken a_kamera dünya-AŞAĞI yönünü gösterir (kamera optik çerçevesi: x sağ, y görüntüde aşağı, z ileri).
  g = a_kamera / |a_kamera|: kamera çerçevesinde birim aşağı vektörü. geometry.py bunu kullanır.
"""
import math
from pathlib import Path

import numpy as np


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

    @property
    def egim(self):
        """Kameranın ufkun altına bakma açısı (derece; + aşağı)."""
        return math.degrees(math.asin(float(np.clip(self.g[2], -1, 1))))

    @property
    def yuvarlanma(self):
        """Görüntü ekseni etrafında dönme (derece; 0 = ufuk yatay)."""
        return math.degrees(math.atan2(-self.g[0], self.g[1]))
