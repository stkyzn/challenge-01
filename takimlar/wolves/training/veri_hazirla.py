#!/usr/bin/env python3
"""otomatik_etiket.py çıktısından eğitim/doğrulama veri seti hazırlar.

- Her dizide "tamam" durumundaki kareler zaman sırasıyla alınır, her N. kare seçilir (ardışık kareler çok benzer).
- Görüntü ve maske 512x288'e (G x Y) KIRPMADAN ölçeklenir: kartta tiovxmultiscaler 640x480'i aynı şekilde
  sıkıştırıyor (docs/DONANIM.md 2.1), eğitim girdisi kartta modele gelenle aynı geometride olmalı.
  Görüntü: INTER_AREA; maske: INTER_NEAREST (sınıf değerleri 0/1/255 korunur).
- Bölme dizi bazında: aynı diziden kare hem eğitimde hem doğrulamada olmaz.

Çıktı (repo DIŞINDA): <cikis>/{egitim,dogrulama}/{goruntuler,maskeler}/<dizi>_<damga>.png + liste.csv + ozet.json
"""
import argparse
import csv
import json
from pathlib import Path

import cv2
import numpy as np

W, H = 512, 288


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--etiket", default="~/Projects/veri/tum_zemin", help="otomatik_etiket.py çıkış kökü")
    ap.add_argument("--videolar", default="~/Projects/videolar", help="TUM dizilerinin bulunduğu klasör")
    ap.add_argument("--cikis", default="~/Projects/veri/kroki_seg")
    ap.add_argument("--egitim", nargs="+", default=["pioneer_slam", "pioneer_slam2", "pioneer_slam3"])
    ap.add_argument("--dogrulama", nargs="*", default=["pioneer_360"])
    ap.add_argument("--her", type=int, default=3, help="her N. kare")
    ap.add_argument("--onek", default="rgbd_dataset_freiburg2_", help="dizi klasörü öneki (fr3: rgbd_dataset_freiburg3_)")
    ap.add_argument("--haric", nargs="*", default=["1311877989.613197"],
                    help="dışlanacak RGB damgaları (gürültülü etiket vb.)")
    a = ap.parse_args()
    etk, vid, out = (Path(p).expanduser() for p in (a.etiket, a.videolar, a.cikis))
    haric = set(a.haric)

    ozet = {"boyut": [W, H], "her": a.her, "haric": sorted(haric), "bolumler": {}}
    for bolum, diziler in (("egitim", a.egitim), ("dogrulama", a.dogrulama)):
        (out / bolum / "goruntuler").mkdir(parents=True, exist_ok=True)
        (out / bolum / "maskeler").mkdir(parents=True, exist_ok=True)
        satirlar, say = [], np.zeros(3, np.int64)  # zemin, engel, yok
        for kisa in diziler:
            ad = f"{a.onek}{kisa}"
            rgb = {}
            for l in (vid / ad / "rgb.txt").read_text().splitlines():
                if l.strip() and not l.startswith("#"):
                    yol = l.split()[1]
                    rgb[Path(yol).stem] = yol
            tamam = [r["rgb"] for r in csv.DictReader(open(etk / ad / "rapor.csv"))
                     if r["durum"] == "tamam" and r["rgb"] not in haric]
            tamam.sort(key=float)
            secim = tamam[::a.her]
            for s in secim:
                im = cv2.imread(str(vid / ad / rgb[s]), cv2.IMREAD_COLOR)
                m = cv2.imread(str(etk / ad / "maskeler" / f"{s}.png"), cv2.IMREAD_UNCHANGED)
                im = cv2.resize(im, (W, H), interpolation=cv2.INTER_AREA)
                m = cv2.resize(m, (W, H), interpolation=cv2.INTER_NEAREST)
                isim = f"{kisa}_{s}.png"
                cv2.imwrite(str(out / bolum / "goruntuler" / isim), im)
                cv2.imwrite(str(out / bolum / "maskeler" / isim), m)
                say += [(m == 1).sum(), (m == 0).sum(), (m == 255).sum()]
                satirlar.append({"dosya": isim, "dizi": kisa, "damga": s})
            print(f"{bolum}: {kisa}: {len(tamam)} uygun kare -> {len(secim)} seçildi", flush=True)
        with open(out / bolum / "liste.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=["dosya", "dizi", "damga"])
            w.writeheader()
            w.writerows(satirlar)
        p = say / max(say.sum(), 1)
        ozet["bolumler"][bolum] = {"diziler": diziler, "kare": len(satirlar),
                                   "piksel_orani": {"zemin": round(float(p[0]), 4), "engel": round(float(p[1]), 4),
                                                    "yok": round(float(p[2]), 4)}}
    (out / "ozet.json").write_text(json.dumps(ozet, ensure_ascii=False, indent=2))
    print(json.dumps(ozet["bolumler"], ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
