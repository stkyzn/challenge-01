#!/usr/bin/env python3
"""Zemin modelinin hata analizi, NYU Depth V2 test bölümünde (eğitimde kullanılmayan sahneler).

Hatalar NYU'nun 40 orijinal sınıfına göre ayrılır:
  sahte zemin  = gerçekte engel, model "zemin" diyor  (tehlikeli: robot çarpar)
  kaçan zemin  = gerçekte zemin, model "engel" diyor  (güvenli ama gereksiz dolaşma)
Kaçan zemin ayrıca parlaklığa (karanlık / normal / parlak) ve görüntüdeki satır bandına göre ayrılır.
Ön işleme training/nyu_hazirla.py ile aynı (kenar 10 px, 512x288'e kırpmadan, insanlı kareler atılır).

    PYTHONPATH=src ~/Projects/egitim-venv/bin/python araclar/hata_analizi.py --cikti /tmp/hata
"""
import argparse
import io
import json
from pathlib import Path

import cv2
import numpy as np
import onnxruntime as ort
import pyarrow.parquet as pq
from PIL import Image

KOK = Path(__file__).resolve().parents[1]
W, H = 512, 288
ZEMIN, INSAN = (2, 20), 31


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--kaynak", default="~/Projects/veri/indir_nyuv2")
    ap.add_argument("--onnx", default=str(KOK / "model" / "kroki_seg.onnx"))
    ap.add_argument("--kenar", type=int, default=10)
    ap.add_argument("--cikti", required=True, help="rapor.json ve en_kotu.jpg buraya")
    ap.add_argument("--en-kotu", type=int, default=12)
    a = ap.parse_args()
    src, out = Path(a.kaynak).expanduser(), Path(a.cikti).expanduser()
    out.mkdir(parents=True, exist_ok=True)
    adlar = {int(k): v for k, v in json.loads((src / "class_names.json").read_text())["id_to_name"].items()}
    label_max = json.loads((src / "scaling_factors.json").read_text())["label_max_value"]
    sess = ort.InferenceSession(a.onnx, providers=["CPUExecutionProvider"])
    gi = sess.get_inputs()[0].name
    k = a.kenar

    conf = np.zeros((2, 2), np.int64)
    sahte = np.zeros(41, np.int64)        # sınıf başına: engel → zemin tahmini
    sinif_top = np.zeros(41, np.int64)    # sınıf başına toplam piksel (etiketli)
    kacan = {"karanlik": [0, 0], "normal": [0, 0], "parlak": [0, 0]}   # [kaçan, toplam zemin]
    bant = np.zeros((4, 2), np.int64)     # görüntü satır bandı (üst→alt) için [kaçan, toplam zemin]
    kareler = []
    pf = pq.ParquetFile(src / "data" / "test-00000-of-00001.parquet")
    for rg in range(pf.num_row_groups):
        for r in pf.read_row_group(rg, columns=["id", "rgb", "semantic"]).to_pylist():
            rgb = np.array(Image.open(io.BytesIO(r["rgb"]["bytes"])).convert("RGB"))
            sem = np.array(Image.open(io.BytesIO(r["semantic"]["bytes"])))
            cls = np.round(sem.astype(np.float32) * (label_max / 65535.0)).astype(np.uint8)
            if (cls == INSAN).any():
                continue
            rgb = cv2.resize(rgb[k:-k, k:-k], (W, H), interpolation=cv2.INTER_AREA)
            cls = cv2.resize(cls[k:-k, k:-k], (W, H), interpolation=cv2.INTER_NEAREST)
            p = sess.run(None, {gi: np.ascontiguousarray(rgb.transpose(2, 0, 1)[None])})[0].reshape(H, W)
            gt = np.where(np.isin(cls, ZEMIN), 1, 0)
            v = cls > 0
            np.add.at(conf, (gt[v], p[v].astype(int)), 1)
            np.add.at(sinif_top, cls[v], 1)
            np.add.at(sahte, cls[v & (gt == 0) & (p == 1)], 1)
            z = v & (gt == 1)
            parlak = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
            for ad, m in (("karanlik", parlak < 60), ("normal", (parlak >= 60) & (parlak < 180)), ("parlak", parlak >= 180)):
                kacan[ad][0] += int((z & m & (p == 0)).sum())
                kacan[ad][1] += int((z & m).sum())
            for b in range(4):
                s = slice(b * H // 4, (b + 1) * H // 4)
                bant[b] += [int((z[s] & (p[s] == 0)).sum()), int(z[s].sum())]
            hata = int((v & (gt != p)).sum())          # sahte + kaçan zemin pikseli
            kareler.append((hata, r["id"], rgb, gt, p, v))

    tp = np.diag(conf).astype(float)
    iou = tp / (conf.sum(0) + conf.sum(1) - tp)
    sahte_top = sahte.sum()
    sira = np.argsort(-sahte)
    rapor = {
        "kare": len(kareler), "iou_engel": round(float(iou[0]), 4), "iou_zemin": round(float(iou[1]), 4),
        "miou": round(float(iou.mean()), 4),
        "sahte_zemin_piksel": int(sahte_top), "kacan_zemin_piksel": int(conf[1, 0]),
        "sahte_zemin_siniflar": [
            {"sinif": adlar[c], "pay": round(float(sahte[c] / sahte_top), 3),
             "sinifin_yuzde_kaci": round(float(sahte[c] / max(sinif_top[c], 1)), 4)}
            for c in sira[:10] if sahte[c] > 0],
        "kacan_zemin_parlaklik": {ad: {"oran": round(x[0] / max(x[1], 1), 4), "zemin_payi": round(x[1] / max(conf[1].sum(), 1), 3)}
                                  for ad, x in kacan.items()},
        "kacan_zemin_satir_bandi_ustten_alta": [round(float(b[0] / max(b[1], 1)), 4) for b in bant],
        "zemin_paspas_ayri": {adlar[c]: {"piksel": int(sinif_top[c])} for c in ZEMIN},
    }
    (out / "rapor.json").write_text(json.dumps(rapor, ensure_ascii=False, indent=2))
    print(json.dumps(rapor, ensure_ascii=False, indent=2))

    # en çok hatalı pikseli olan kareler (IoU'ya göre sıralamak zeminsiz karelerde birkaç pikseli öne çıkarır):
    # görüntü | bindirme (yeşil doğru zemin, kırmızı sahte zemin, mavi kaçan zemin)
    kotu = sorted(kareler, key=lambda x: -x[0])[: a.en_kotu]
    satirlar = []
    for hata, kid, rgb, gt, p, v in kotu:
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        renk = np.zeros_like(bgr)
        renk[v & (gt == 1) & (p == 1)] = (0, 180, 0)
        renk[v & (gt == 0) & (p == 1)] = (0, 0, 255)
        renk[v & (gt == 1) & (p == 0)] = (255, 80, 0)
        ust = cv2.addWeighted(bgr, 0.55, renk, 0.45, 0)
        cv2.putText(ust, f"nyu_{kid} hatali piksel %{100 * hata / (W * H):.0f}", (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        satirlar.append(np.hstack([bgr, ust]))
    if satirlar:
        cv2.imwrite(str(out / "en_kotu.jpg"), np.vstack(satirlar), [cv2.IMWRITE_JPEG_QUALITY, 80])


if __name__ == "__main__":
    main()
