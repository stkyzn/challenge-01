"""Jüri değerlendirmesi: test-seti/ üzerinde zemin segmentasyonu mIoU + kartta gecikme → sonuc.json.

Test seti biçimi (docs.t3gemstone.org, Test Seti Biçimleri → Segmentasyon):
  siniflar.txt          satır sırası = sınıf numarası (bizde 0 engel, 1 zemin)
  goruntuler/<ad>.jpg|png
  maskeler/<ad>.png     tek kanallı 8 bit, görüntüyle aynı boyut; 255 = yok sayılır
Yöntem: görüntü eğitimdeki gibi KIRPMADAN modele (512x288, INTER_AREA) ölçeklenir; tahmin maskenin özgün boyutuna
INTER_NEAREST ile büyütülür ve IoU orada hesaplanır (255 hariç). mIoU = sınıf IoU'larının ortalaması.
Süre: ön işleme + model + tahminin büyütülmesi (disk okuma/yazma hariç), ilk ISINMA kare ölçüme katılmaz.
`sonuc.json` alanları: olcum/README.md.

Kartta (root + /opt/t3-edgeai-env): PYTHONPATH=src python3 -m kroki.degerlendir --test-seti test-seti --cikti /tmp/c
PC'de (CPU):                         ... --cpu
"""
import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

from kroki.tools.canli import oturum

KOK = Path(__file__).resolve().parents[2]
SINIFLAR = ["engel", "zemin"]       # model çıktısı: 0 engel, 1 zemin (training/veri_hazirla.py)
ISINMA = 5


def oku_siniflar(yol):
    return [s.strip() for s in yol.read_text(encoding="utf-8").splitlines() if s.strip()]


def ornekler(test_seti):
    g, m = test_seti / "goruntuler", test_seti / "maskeler"
    if not g.is_dir() or not m.is_dir():
        sys.exit(f"HATA: {test_seti} altında goruntuler/ ve maskeler/ olmalı")
    cift = []
    for im in sorted(p for p in g.iterdir() if p.suffix.lower() in (".jpg", ".jpeg", ".png")):
        mk = m / (im.stem + ".png")
        if not mk.is_file():
            sys.exit(f"HATA: {im.name} için maske yok ({mk.name})")
        cift.append((im, mk))
    if not cift:
        sys.exit(f"HATA: {g} boş")
    return cift


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--test-seti", required=True)
    ap.add_argument("--cikti", required=True, help="sonuc.json (ve tahminler/) buraya yazılır")
    ap.add_argument("--onnx", default=str(KOK / "model" / "kroki_seg.onnx"))
    ap.add_argument("--artifacts", default=str(KOK / "model" / "artifacts"))
    ap.add_argument("--cpu", action="store_true", help="TIDL yerine CPU (PC'de deneme)")
    ap.add_argument("--tahmin-yaz", action="store_true", help="tahmin maskelerini cikti/tahminler/ altına yaz")
    a = ap.parse_args()
    ts, cikti = Path(a.test_seti), Path(a.cikti)
    cikti.mkdir(parents=True, exist_ok=True)

    sn = ts / "siniflar.txt"
    if sn.is_file() and oku_siniflar(sn) != SINIFLAR:
        sys.exit(f"HATA: siniflar.txt {oku_siniflar(sn)} ≠ model sınıfları {SINIFLAR}")
    cift = ornekler(ts)

    sess = oturum(a.onnx, a.artifacts, a.cpu)
    giris = sess.get_inputs()[0].name
    H, W = sess.get_inputs()[0].shape[2:]
    hizlandirici = "TIDL (C7x/MMA)" if sess.get_providers()[0].startswith("TIDL") else "CPU"
    print(f"{len(cift)} örnek | model {W}x{H} | {hizlandirici}", flush=True)
    if a.tahmin_yaz:
        (cikti / "tahminler").mkdir(exist_ok=True)

    K = len(SINIFLAR)
    conf = np.zeros((K, K), np.int64)                # satır: gerçek, sütun: tahmin
    toplam_ms, model_ms = [], []
    for i, (im_yol, mk_yol) in enumerate(cift):
        bgr = cv2.imread(str(im_yol), cv2.IMREAD_COLOR)
        gt = cv2.imread(str(mk_yol), cv2.IMREAD_UNCHANGED)
        if bgr is None or gt is None:
            sys.exit(f"HATA: okunamadı: {im_yol.name} / {mk_yol.name}")
        if gt.ndim != 2 or gt.shape != bgr.shape[:2]:
            sys.exit(f"HATA: {mk_yol.name} tek kanallı ve görüntüyle aynı boyutta olmalı "
                     f"(maske {gt.shape}, görüntü {bgr.shape[:2]})")
        t0 = time.perf_counter()
        x = cv2.resize(bgr, (W, H), interpolation=cv2.INTER_AREA)[:, :, ::-1].transpose(2, 0, 1)[None]
        t1 = time.perf_counter()
        p = sess.run(None, {giris: np.ascontiguousarray(x)})[0].reshape(H, W).astype(np.uint8)
        t2 = time.perf_counter()
        p = cv2.resize(p, (gt.shape[1], gt.shape[0]), interpolation=cv2.INTER_NEAREST)
        t3 = time.perf_counter()
        if i >= ISINMA or len(cift) <= ISINMA:
            toplam_ms.append((t3 - t0) * 1000)
            model_ms.append((t2 - t1) * 1000)
        v = gt != 255
        bilinmeyen = np.unique(gt[v][gt[v] >= K])
        if len(bilinmeyen):
            sys.exit(f"HATA: {mk_yol.name} içinde sınıf dışı değer(ler) {bilinmeyen.tolist()} (izinli: 0..{K - 1}, 255)")
        np.add.at(conf, (gt[v].astype(int), p[v].astype(int)), 1)
        if a.tahmin_yaz:
            cv2.imwrite(str(cikti / "tahminler" / mk_yol.name), p)

    tp = np.diag(conf).astype(float)
    birlesim = conf.sum(0) + conf.sum(1) - tp
    iou = np.where(birlesim > 0, tp / np.maximum(birlesim, 1), np.nan)
    miou = float(np.nanmean(iou))
    ort, p95 = float(np.mean(toplam_ms)), float(np.percentile(toplam_ms, 95))
    sonuc = {
        "metrik_adi": "mIoU",
        "metrik_degeri": round(miou, 4),
        "fps": round(1000.0 / ort, 2),
        "gecikme_ort_ms": round(ort, 2),
        "gecikme_p95_ms": round(p95, 2),
        "ornek_sayisi": len(cift),
        "ek_metrikler": {
            **{f"iou_{s}": round(float(iou[k]), 4) for k, s in enumerate(SINIFLAR) if not np.isnan(iou[k])},
            "piksel_dogrulugu": round(float(tp.sum() / max(conf.sum(), 1)), 4),
            "model_ms_ort": round(float(np.mean(model_ms)), 2),
        },
    }
    (cikti / "sonuc.json").write_text(json.dumps(sonuc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(sonuc, ensure_ascii=False, indent=2), flush=True)
    print(f"hızlandırıcı: {hizlandirici}; gecikme = ön işleme + model + büyütme (disk hariç, ilk {ISINMA} kare ısınma)")


if __name__ == "__main__":
    main()
