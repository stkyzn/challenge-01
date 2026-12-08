"""YALNIZCA GELİŞTİRME VE ÖLÇÜM: kroki.app'i kayıtlı TUM verisiyle çalıştırır (kamera düzeneği yokken).

Eğim TUM accelerometer.txt'den (TumEgim), kamera iç parametreleri TUM Kinect'ten (K_TUM); diğer tüm seçenekler
kroki.app ile aynıdır (--imu verilmez). Kartta (root + /opt/t3-edgeai-env, takım klasöründe):
  PYTHONPATH=src python3 araclar/app_tum.py --tum /home/gemstone/videolar/tum_pioneer_360 \\
      --source file:/home/gemstone/videolar/pioneer_360.mp4 --yayin 8080 --sure 60 --poz-kayit /tmp/poz.csv
"""
import argparse
import sys

from tum import K_TUM, TUM_BOYUT, TumEgim

from kroki import app


def main():
    if "-h" in sys.argv or "--help" in sys.argv:
        print(__doc__)
        app.main(["--help"], egim_kaynagi=object())
    ap = argparse.ArgumentParser(add_help=False)
    ap.add_argument("--tum", required=True, help="TUM dizini (accelerometer.txt + rgb.txt)")
    a, kalan = ap.parse_known_args()
    app.main(kalan, egim_kaynagi=TumEgim(a.tum), kamera=(K_TUM, TUM_BOYUT))


if __name__ == "__main__":
    sys.exit(main())
