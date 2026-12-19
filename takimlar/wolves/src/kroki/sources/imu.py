"""Kartın IMU'su (canlı): ICM-20948 (SPI). imu/imu-udp (C, 100 Hz, jiroskop + ivmeölçer + manyetometre,
Mahony AHRS) yön dördeyini UDP ile 127.0.0.1'e gönderir; KartImu aynı kartta dinler (ağ yok).

(Geliştirmede kamera yokken kullanılan TUM ivme kaydı okuyucusu araclar/tum.py'dedir; canlı sistemin parçası değildir.)
"""
import collections
import socket
import threading
import time

import numpy as np


class KartImu:
    """Kartın IMU'su, imu/imu-udp üzerinden (kartta: sudo imu/imu-udp --udp 127.0.0.1).

    Paket: her döngüde (100 Hz) bir satır "w x y z": AHRS'nin gövde → dünya dördeyi; dünya NWU
    (+X manyetik kuzey, +Y batı, +Z yukarı), gövde = ICM-20948 ekseni (kart düzken ivmeölçer +Z'de +1 g).
    Ağ yok: gönderen ve dinleyen aynı kartta, 127.0.0.1 (loopback).
    Jiroskop AHRS içinde ivmeyle birleştirildiği için hızlanmada eğim kaymaz; ayrıca alçak geçiren filtre gerekmez.
    """

    def __init__(self, port=5005, host="127.0.0.1"):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((host, port))
        self.sock.settimeout(0.2)
        self.q = None            # (w, x, y, z)
        self.t = None            # son paketin alındığı an (time.monotonic)
        self.n = 0
        self.gecmis = collections.deque(maxlen=200)   # (t, q): son ~2 sn; kare çekildiği andaki yön için
        self._calis = True
        self._is = threading.Thread(target=self._dongu, daemon=True)
        self._is.start()

    def _dongu(self):
        while self._calis:
            try:
                veri = self.sock.recv(128)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                q = tuple(float(x) for x in veri.split()[:4])
            except ValueError:
                continue
            if len(q) == 4:
                self.q, self.t = q, time.monotonic()
                self.gecmis.append((self.t, q))
                self.n += 1

    def bekle(self, sure=3.0, oturma=1.0):
        """İlk paketi bekler (gelmezse imu-udp çalışmıyor demektir), sonra oturma sn daha bekler:
        AHRS açılışta birim dördeyden ölçülen yöne atlar (kartta ölçüldü: ilk paketlerde ~180° sıçrama)."""
        bitis = time.monotonic() + sure
        while self.q is None and time.monotonic() < bitis:
            time.sleep(0.01)
        if self.q is None:
            raise RuntimeError("kart IMU'sundan veri yok: önce 'sudo imu/imu-udp --udp 127.0.0.1' çalıştırın")
        time.sleep(oturma)

    def yas(self):
        """Son paketin yaşı (sn); büyükse imu-udp durmuş olabilir."""
        return float("inf") if self.t is None else time.monotonic() - self.t

    def q_an(self, t=None):
        """t anına (time.monotonic; ör. karenin çekildiği an) en yakın dördey; t None ise en sonuncusu."""
        if t is None or not self.gecmis:
            return self.q
        while True:   # okuma iş parçacığı eklerken deque üzerinde gezinmek RuntimeError verir: anlık kopya al
            try:
                gecmis = tuple(self.gecmis)
                break
            except RuntimeError:
                continue
        en = min(reversed(gecmis), key=lambda e: abs(e[0] - t))
        return en[1]

    @staticmethod
    def R_dg(q):
        """Gövde → dünya (NWU) dönüş matrisi."""
        w, x, y, z = q
        return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                         [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                         [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])

    def asagi(self, t=None):
        """Dünya-aşağı yönü, IMU gövde ekseninde (birim vektör): R_dg^T @ (0, 0, -1) = -(R_dg'nin 3. satırı)."""
        return -self.R_dg(self.q_an(t))[2]

    def baslik(self, R_cam_imu, t=None):
        """Kameranın baktığı yönün yatay açısı (radyan; yukarıdan bakınca saat yönü tersine +, odometriyle aynı).
        Kamera ileri ekseni (z) dünyaya taşınıp yatay düzleme izdüşürülür: takılış yönünden bağımsız; kamera
        dik aşağı bakmadıkça tanımlı."""
        ileri = self.R_dg(self.q_an(t)) @ (np.asarray(R_cam_imu).T @ np.array([0.0, 0.0, 1.0]))
        return float(np.arctan2(ileri[1], ileri[0]))

    def yaw(self):
        """Gövdenin Z ekseni etrafındaki yönü (radyan, kuzeyden saat yönü tersine)."""
        w, x, y, z = self.q
        return float(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))

    def kapat(self):
        self._calis = False
        self.sock.close()
