#!/usr/bin/env python3
"""NYU Depth v2 (1449 etiketli kare, 40 sınıf) → KROKİ iki sınıflı veri seti.

Kaynak: Hugging Face jagennath-hari/nyuv2 (resmi NYU .mat dosyasının resmi olmayan parquet kopyası;
resmi sunucu horatio.cs.nyu.edu 7 Ara 2026'da yanıt vermedi). Atıf: Silberman vd., "Indoor Segmentation and
Support Inference from RGBD Images", ECCV 2012.
Etiket çözme (kopyanın README'si): sinif = round(deger * label_max / 65535), label_max = 40.

Eşleme: floor(2), floor mat(20) → 1 zemin; 0 (etiketsiz) → 255 yok say; diğer tüm sınıflar → 0 engel.
İnsan (person, 31) içeren kareler ATILIR (proje kuralı).
Kenardaki beyaz Kinect çerçevesi KENAR piksel kırpılır; sonra 512x288'e kırpmadan ölçeklenir (kartla aynı geometri).
Bölme: NYU train+val → egitim_nyu, NYU test → dogrulama_nyu (NYU sahne ayrımı korunur).

Ortam: ~/Projects/egitim-venv (pyarrow 14.0.2)
Çıktı (repo DIŞINDA): <cikis>/{egitim_nyu,dogrulama_nyu}/{goruntuler,maskeler}/nyu_<id>.png + liste.csv
"""
import argparse
import csv
import io
import json
from pathlib import Path

import cv2
import numpy as np
import pyarrow.parquet as pq
from PIL import Image

W, H = 512, 288
ZEMIN, INSAN = (2, 20), 31


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--kaynak", default="~/Projects/veri/indir_nyuv2")
    ap.add_argument("--cikis", default="~/Projects/veri/kroki_seg")
    ap.add_argument("--kenar", type=int, default=10, help="kırpılacak kenar (piksel, 640x480'de)")
    a = ap.parse_args()
    src, out = Path(a.kaynak).expanduser(), Path(a.cikis).expanduser()
    label_max = json.loads((src / "scaling_factors.json").read_text())["label_max_value"]
    k = a.kenar
    ozet = {}
    for bolum, parcalar in (("egitim_nyu", ("train", "val")), ("dogrulama_nyu", ("test",))):
        (out / bolum / "goruntuler").mkdir(parents=True, exist_ok=True)
        (out / bolum / "maskeler").mkdir(parents=True, exist_ok=True)
        satir, atilan, say = [], 0, np.zeros(3, np.int64)
        for p in parcalar:
            pf = pq.ParquetFile(src / "data" / f"{p}-00000-of-00001.parquet")
            for rg in range(pf.num_row_groups):
                for r in pf.read_row_group(rg, columns=["id", "rgb", "semantic"]).to_pylist():
                    rgb = np.array(Image.open(io.BytesIO(r["rgb"]["bytes"])).convert("RGB"))
                    sem = np.array(Image.open(io.BytesIO(r["semantic"]["bytes"])))
                    cls = np.round(sem.astype(np.float32) * (label_max / 65535.0)).astype(np.uint8)
                    if (cls == INSAN).any():
                        atilan += 1
                        continue
                    m = np.zeros_like(cls)
                    m[np.isin(cls, ZEMIN)] = 1
                    m[cls == 0] = 255
                    rgb, m = rgb[k:-k, k:-k], m[k:-k, k:-k]
                    rgb = cv2.resize(rgb, (W, H), interpolation=cv2.INTER_AREA)
                    m = cv2.resize(m, (W, H), interpolation=cv2.INTER_NEAREST)
                    isim = f"nyu_{r['id']}.png"
                    cv2.imwrite(str(out / bolum / "goruntuler" / isim), rgb[:, :, ::-1])
                    cv2.imwrite(str(out / bolum / "maskeler" / isim), m)
                    say += [(m == 1).sum(), (m == 0).sum(), (m == 255).sum()]
                    satir.append({"dosya": isim, "dizi": f"nyu_{p}", "damga": r["id"]})
        with open(out / bolum / "liste.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=["dosya", "dizi", "damga"])
            w.writeheader()
            w.writerows(satir)
        pr = say / max(say.sum(), 1)
        ozet[bolum] = {"kare": len(satir), "insan_nedeniyle_atilan": atilan,
                       "zemin": round(float(pr[0]), 4), "engel": round(float(pr[1]), 4), "yok": round(float(pr[2]), 4)}
        print(bolum, ozet[bolum], flush=True)
    (out / "ozet_nyu.json").write_text(json.dumps(ozet, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
