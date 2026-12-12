#!/usr/bin/env python3
"""Kamera iç parametreleri (K, bozulma) — satranç tahtasıyla → config/kroki.yaml → kamera.

Kamera takılınca bir kez. Tahtayı (düz bir yüzeye yapıştırılmış çıktı) kameraya farklı açılardan, mesafelerden ve
görüntünün köşelerine yakın konumlarda gösteren 20–40 sn'lik bir video yeterli. Kartta ekran yok: önce videoyu kaydet
(ya da --kaynak /dev/videoN ile doğrudan oku), bulunan kareler --kareler klasörüne yazılır.

  --tahta 9x6   : İÇ köşe sayısı (kare sayısı değil): 10x7 karelik tahtada 9x6.
  --kare-mm 25  : bir karenin kenarı (cetvelle ölç; K'yı değil, yalnız dış parametreleri etkiler).
  --boyut 640x480 : K bu çözünürlük için yazılır (app.py'nin kameradan aldığı boyut). Video başka boyuttaysa
                    K ölçeklenir (en-boy oranı aynı olmalı).

Örnek:  python3 araclar/kamera_kalib.py --kaynak kalib.mp4 --tahta 9x6 --kare-mm 25 --yaz
Kabul: RMS yeniden izdüşüm hatası < 0,5 px iyi, > 1 px ise kareleri / tahta düzlüğünü kontrol et.
"""
import argparse
import sys
from pathlib import Path

import cv2
import numpy as np
import yaml

KOK = Path(__file__).resolve().parents[1]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--kaynak", required=True, help="video dosyası, görüntü klasörü ya da /dev/videoN")
    ap.add_argument("--tahta", default="9x6", help="iç köşe sayısı GxY")
    ap.add_argument("--kare-mm", type=float, default=25.0)
    ap.add_argument("--boyut", default="640x480", help="K'nın yazılacağı çözünürlük")
    ap.add_argument("--aralik", type=float, default=0.5, help="videoda kaç saniyede bir kare denensin")
    ap.add_argument("--en-cok", type=int, default=40, help="kalibrasyona giren en çok kare")
    ap.add_argument("--kareler", default="", help="köşesi bulunan kareleri (çizimli) bu klasöre yaz")
    ap.add_argument("--yaz", action="store_true", help="sonucu config/kroki.yaml → kamera'ya yaz")
    a = ap.parse_args()
    gx, gy = (int(v) for v in a.tahta.lower().split("x"))
    hw, hh = (int(v) for v in a.boyut.lower().split("x"))

    nesne = np.zeros((gx * gy, 3), np.float32)
    nesne[:, :2] = np.mgrid[0:gx, 0:gy].T.reshape(-1, 2) * a.kare_mm / 1000.0
    kriter = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3)

    def kareler():
        k = Path(a.kaynak).expanduser()
        if k.is_dir():
            for p in sorted(k.iterdir()):
                if p.suffix.lower() in (".jpg", ".jpeg", ".png"):
                    yield cv2.imread(str(p))
            return
        cap = cv2.VideoCapture(a.kaynak if a.kaynak.startswith("/dev/") else str(k))
        if not cap.isOpened():
            sys.exit(f"HATA: açılamadı: {a.kaynak}")
        fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
        adim, i = max(1, round(a.aralik * fps)), 0
        while cap.grab():
            if i % adim == 0:
                ok, f = cap.retrieve()
                if ok:
                    yield f
            i += 1
        cap.release()

    noktalar, boyut, denenen = [], None, 0
    if a.kareler:
        Path(a.kareler).mkdir(parents=True, exist_ok=True)
    for f in kareler():
        if f is None:
            continue
        denenen += 1
        boyut = boyut or (f.shape[1], f.shape[0])
        if (f.shape[1], f.shape[0]) != boyut:
            sys.exit("HATA: kareler farklı boyutta")
        gri = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)
        ok, kose = cv2.findChessboardCorners(gri, (gx, gy), cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
        if not ok:
            continue
        kose = cv2.cornerSubPix(gri, kose, (11, 11), (-1, -1), kriter)
        noktalar.append(kose)
        if a.kareler:
            cv2.drawChessboardCorners(f, (gx, gy), kose, ok)
            cv2.imwrite(str(Path(a.kareler) / f"k{len(noktalar):03d}.jpg"), f)
    print(f"{denenen} kare denendi, {len(noktalar)} karede tahta bulundu (boyut {boyut})")
    if len(noktalar) < 8:
        sys.exit("HATA: en az 8 kare gerekli (tahta tamamen görünür ve keskin olmalı; --tahta iç köşe sayısı mı?)")
    if len(noktalar) > a.en_cok:                       # zamana yayılmış eşit aralıklı seçim
        sec = np.linspace(0, len(noktalar) - 1, a.en_cok).round().astype(int)
        noktalar = [noktalar[i] for i in sec]

    rms, K, bozulma, _, _ = cv2.calibrateCamera([nesne] * len(noktalar), noktalar, boyut, None, None)
    sx, sy = hw / boyut[0], hh / boyut[1]
    if abs(sx - sy) > 0.01:
        sys.exit(f"HATA: en-boy oranı farklı: kalibrasyon {boyut}, hedef {hw}x{hh}")
    Kh = K.copy()
    Kh[0] *= sx
    Kh[1] *= sy
    yatay = 2 * np.degrees(np.arctan(hw / (2 * Kh[0, 0])))
    print(f"RMS yeniden izdüşüm hatası: {rms:.3f} px ({len(noktalar)} kare)")
    print(f"K ({hw}x{hh}): fx {Kh[0, 0]:.1f} fy {Kh[1, 1]:.1f} cx {Kh[0, 2]:.1f} cy {Kh[1, 2]:.1f} | yatay görüş {yatay:.1f}°")
    print("bozulma (k1 k2 p1 p2 k3):", np.round(bozulma.ravel(), 4).tolist())
    if rms > 1.0:
        print("UYARI: RMS > 1 px; yazmadan önce kareleri kontrol et")

    if a.yaz:
        yol = KOK / "config" / "kroki.yaml"
        c = yaml.safe_load(yol.read_text())
        c["kamera"] = {
            "K": [[round(float(v), 2) for v in r] for r in Kh],
            "boyut": [hw, hh],
            "bozulma": [round(float(v), 5) for v in bozulma.ravel()],
            "olculdu": True,
            "aciklama": f"araclar/kamera_kalib.py: {len(noktalar)} kare, RMS {rms:.3f} px, tahta {gx}x{gy} "
                        f"{a.kare_mm} mm, ölçüm boyutu {boyut[0]}x{boyut[1]}. Bozulma şimdilik uygulamada kullanılmıyor.",
        }
        bas = "".join(s for s in yol.read_text().splitlines(keepends=True) if s.startswith("#"))
        yol.write_text(bas + yaml.safe_dump(c, allow_unicode=True, sort_keys=False))
        print(f"yazıldı: {yol} → kamera")


if __name__ == "__main__":
    main()
