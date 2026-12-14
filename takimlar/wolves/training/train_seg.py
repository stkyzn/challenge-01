#!/usr/bin/env python3
"""Zemin segmentasyonu ince ayarı (CPU): TI deeplabv3plus_mobilenetv2_tv_edgeailite, COCOSeg21 ön-eğitimli.

Sınıflar: 0 = engel, 1 = zemin, 255 = yok sayılır (kayba ve skora girmez).
Girdi: RGB, 288x512, (piksel - 128) / 64 (TI edgeai-tensorvision varsayılanı; modelzoo yapılandırması:
input_mean 128, input_scale 0.015625). Model girdiyi liste olarak alır: model([x]).
Eğitim modunda çıktı [B,2,H,W] puan; değerlendirme modunda [B,1,H,W] sınıf haritası (model içinde argmax).

Ortam: ~/Projects/egitim-venv (Python 3.10, torch 2.4.0+cpu). TI kodu --ti klasöründen yüklenir.
Çalıştırma (repo kökünden değil, takimlar/wolves içinden):
    ~/Projects/egitim-venv/bin/python training/train_seg.py
Kısa deneme:  ... train_seg.py --deneme
Önceki modelden: ... train_seg.py --baslangic ~/Projects/veri/egitim/<kosu>/en_iyi.pth --tur 6
Kaldığı yerden: ... train_seg.py --devam ~/Projects/veri/egitim/<kosu>/son.pth

Çıktı (repo DIŞINDA): <cikis>/<tarih>/ en_iyi.pth, son.pth, gunluk.csv, onizleme/tur_XX.jpg
"""
import argparse
import csv
import datetime
import json
import os
import sys
import time
import warnings
from pathlib import Path

import cv2
import numpy as np

MEAN, SCALE = 128.0, 1.0 / 64.0
SINIFLAR = ("engel", "zemin")


def ti_model(ti_root, pretrained):
    ti = Path(ti_root).expanduser()
    sys.path[:0] = [str(ti / "edgeai-tensorvision"), str(ti / "edgeai-modeloptimization" / "torchmodelopt")]
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        from edgeai_tensorvision.xvision.models.pixel2pixel import deeplabv3plus_edgeailite as D
        from edgeai_torchmodelopt import xnn
    cfg = xnn.utils.ConfigNode()
    cfg.output_channels = [2]
    cfg.output_type = ["segmentation"]
    cfg.input_channels = (3,)
    cfg.num_decoders = None
    r = D.deeplabv3plus_mobilenetv2_tv_edgeailite(cfg, pretrained=pretrained)
    return r[0] if isinstance(r, tuple) else r


def yukle(bolum_dir):
    """Tüm bölümü belleğe alır: görüntüler RGB uint8 (N,H,W,3), maskeler uint8 (N,H,W)."""
    names = [r["dosya"] for r in csv.DictReader(open(bolum_dir / "liste.csv"))]
    ims = np.stack([cv2.imread(str(bolum_dir / "goruntuler" / n))[:, :, ::-1] for n in names])
    ms = np.stack([cv2.imread(str(bolum_dir / "maskeler" / n), cv2.IMREAD_UNCHANGED) for n in names])
    return names, ims, ms


def artir(im, m, rng):
    """Veri çoğaltma: yatay çevirme, ölçekle-kırp (1.0–1.4; %20 alt yarıdan 1.6–2.6 "yere yakın bakış"), döndürme ±8°, renk kazancı, parlaklık/kontrast, loş ortam (gama), bulanıklık, gürültü."""
    H, W = m.shape
    if rng.random() < 0.5:
        im, m = im[:, ::-1], m[:, ::-1]
    # yere yakından bakış (14 Ara, fr1_floor testi: ufuk/mobilya görünmeyince zemin parçaları engel sanılıyordu):
    # görüntünün alt kısmına güçlü yakınlaştırma → çerçeveyi büyük ölçüde zemin dolduruyor
    yakin = rng.random() < 0.2
    s = rng.uniform(1.6, 2.6) if yakin else rng.uniform(1.0, 1.4)
    if s > 1.01:
        h2, w2 = int(H * s), int(W * s)
        im = cv2.resize(np.ascontiguousarray(im), (w2, h2), interpolation=cv2.INTER_LINEAR)
        m = cv2.resize(np.ascontiguousarray(m), (w2, h2), interpolation=cv2.INTER_NEAREST)
        y = rng.integers((h2 - H) // 2, h2 - H + 1) if yakin else rng.integers(0, h2 - H + 1)
        x = rng.integers(0, w2 - W + 1)
        im, m = im[y:y + H, x:x + W], m[y:y + H, x:x + W]
    if rng.random() < 0.5:  # elde tutulan kamera: hafif yuvarlanma (±8°), dışarıda kalan maske 255
        R = cv2.getRotationMatrix2D((W / 2, H / 2), rng.uniform(-8, 8), 1.0)
        im = cv2.warpAffine(np.ascontiguousarray(im), R, (W, H), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
        m = cv2.warpAffine(np.ascontiguousarray(m), R, (W, H), flags=cv2.INTER_NEAREST, borderValue=255)
    im = im.astype(np.float32)
    if rng.random() < 0.5:  # farklı kameraların renk tonu: kanal başına kazanç
        im = im * rng.uniform(0.85, 1.15, 3).astype(np.float32)
    a, b = rng.uniform(0.75, 1.25), rng.uniform(-25, 25)
    im = np.clip(im * a + b, 0, 255)
    if rng.random() < 0.25:  # loş ortam (hata analizi 8 Ara: karanlıkta kaçan zemin %21): gama ↑ + kararma
        im = 255.0 * (im / 255.0) ** rng.uniform(1.3, 2.2) * rng.uniform(0.45, 0.8)
        if rng.random() < 0.5:  # düşük ışıkta sensör gürültüsü belirginleşir
            im = np.clip(im + rng.normal(0, rng.uniform(3, 8), im.shape).astype(np.float32), 0, 255)
    if rng.random() < 0.2:  # hareket/odak bulanıklığı
        im = cv2.GaussianBlur(im, (0, 0), rng.uniform(0.5, 1.5))
    if rng.random() < 0.2:  # sensör gürültüsü
        im = np.clip(im + rng.normal(0, rng.uniform(2, 6), im.shape).astype(np.float32), 0, 255)
    return im, np.ascontiguousarray(m)


def to_tensor(torch, ims):
    x = (np.asarray(ims, np.float32) - MEAN) * SCALE
    return torch.from_numpy(np.ascontiguousarray(x.transpose(0, 3, 1, 2)))


def iou_birikim(pred, gt, conf):
    v = gt != 255
    np.add.at(conf, (gt[v].astype(np.int64), pred[v].astype(np.int64)), 1)


def iou_hesap(conf):
    tp = np.diag(conf).astype(np.float64)
    iou = tp / np.maximum(conf.sum(0) + conf.sum(1) - tp, 1)
    acc = tp.sum() / max(conf.sum(), 1)
    return iou, float(iou.mean()), float(acc)


def onizleme(ims, ms, preds, path):
    renk = np.array([[230, 0, 0], [0, 200, 0]], np.uint8)  # RGB: engel kırmızı, zemin yeşil
    satir = []
    for im, m, p in zip(ims, ms, preds):
        def boya(lbl):
            o = im.copy()
            for c in (0, 1):
                o[lbl == c] = renk[c]
            o[lbl == 255] = (128, 128, 128)
            return cv2.addWeighted(im, 0.5, o, 0.5, 0)
        t = [im.copy(), boya(m), boya(p)]
        for img, yazi in zip(t, ("goruntu", "etiket (dogru cevap)", "model tahmini")):
            cv2.putText(img, yazi, (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
        satir.append(np.hstack(t))
    cv2.imwrite(str(path), np.vstack(satir)[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 85])


def dogrula(torch, model, names, ims, ms, bs):
    model.eval()
    conf = np.zeros((2, 2), np.int64)
    preds = []
    with torch.no_grad():
        for i in range(0, len(ims), bs):
            out = model([to_tensor(torch, ims[i:i + bs])])
            out = out[0] if isinstance(out, (list, tuple)) else out
            p = out[:, 0].numpy().astype(np.uint8) if out.shape[1] == 1 else out.argmax(1).numpy().astype(np.uint8)
            iou_birikim(p, ms[i:i + bs], conf)
            preds.append(p)
    model.train()
    return iou_hesap(conf), np.concatenate(preds)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--veri", default="~/Projects/veri/kroki_seg")
    ap.add_argument("--cikis", default="~/Projects/veri/egitim")
    ap.add_argument("--ti", default="~/Projects/edgeai-tensorlab-r11.0")
    ap.add_argument("--onegitimli", default="~/Projects/veri/onegitimli/dlv3p_mnv2_cocoseg21.pth")
    ap.add_argument("--tur", type=int, default=12, help="epoch sayısı")
    ap.add_argument("--batch", type=int, default=8)
    ap.add_argument("--lr", type=float, default=2e-4)
    ap.add_argument("--wd", type=float, default=1e-4)
    ap.add_argument("--yazdir", type=int, default=20, help="her N adımda bir ilerleme satırı")
    ap.add_argument("--devam", default="", help="son.pth yolundan devam et")
    ap.add_argument("--egitim", nargs="+", default=["egitim", "egitim_nyu"], help="--veri altındaki eğitim klasörleri")
    ap.add_argument("--dogrulama", nargs="+", default=["dogrulama", "dogrulama_nyu"],
                    help="doğrulama klasörleri; en iyi model bunların mIoU ortalamasıyla seçilir")
    ap.add_argument("--baslangic", default="", help="önceden eğitilmiş en_iyi.pth'den başla (ince ayar)")
    ap.add_argument("--deneme", action="store_true", help="kısa deneme: 15 adım + 40 doğrulama karesi")
    ap.add_argument("--tohum", type=int, default=0)
    a = ap.parse_args()

    import torch
    torch.manual_seed(a.tohum)
    rng = np.random.default_rng(a.tohum)
    cv2.setNumThreads(1)

    veri = Path(a.veri).expanduser()
    print("veri yükleniyor...", flush=True)
    parca = [yukle(veri / b) for b in a.egitim]
    tr_n = sum((p[0] for p in parca), [])
    tr_im = np.concatenate([p[1] for p in parca])
    tr_m = np.concatenate([p[2] for p in parca])
    vals = {}  # ad -> (names, ims, ms)
    for b in a.dogrulama:
        n_, i_, m_ = yukle(veri / b)
        vals[b] = (n_[:40], i_[:40], m_[:40]) if a.deneme else (n_, i_, m_)
    print(f"eğitim {len(tr_n)} kare ({', '.join(f'{b} {len(p[0])}' for b, p in zip(a.egitim, parca))}); "
          f"doğrulama: {', '.join(f'{b} {len(v[0])}' for b, v in vals.items())}", flush=True)
    del parca

    model = ti_model(a.ti, str(Path(a.onegitimli).expanduser()))
    if a.baslangic:  # önceki eğitimimizden devam (ince ayar), optimizer sıfırdan
        model.load_state_dict(torch.load(Path(a.baslangic).expanduser(), map_location="cpu",
                                         weights_only=False)["model"])
        print(f"başlangıç ağırlıkları: {a.baslangic}", flush=True)
    opt = torch.optim.AdamW(model.parameters(), lr=a.lr, weight_decay=a.wd)
    adim_tur = len(tr_n) // a.batch
    toplam = a.tur * adim_tur
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, max_lr=a.lr, total_steps=toplam, pct_start=0.1)
    bas_tur, en_iyi = 0, -1.0
    if a.deneme:  # denemede zamanlayıcı yok: sabit lr ile kısa koşu
        for g in opt.param_groups:
            g["lr"] = a.lr

    if a.devam:
        ck = torch.load(Path(a.devam).expanduser(), map_location="cpu", weights_only=False)
        model.load_state_dict(ck["model"])
        opt.load_state_dict(ck["opt"])
        sched.load_state_dict(ck["sched"])
        bas_tur, en_iyi = ck["tur"] + 1, ck["en_iyi"]
        kosu = Path(a.devam).expanduser().parent
        print(f"devam: tur {bas_tur + 1}'den, en iyi mIoU {en_iyi:.4f}", flush=True)
    else:
        kosu = Path(a.cikis).expanduser() / (datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
                                              + ("-deneme" if a.deneme else ""))
    (kosu / "onizleme").mkdir(parents=True, exist_ok=True)
    (kosu / "ayarlar.json").write_text(json.dumps(vars(a), ensure_ascii=False, indent=2))
    gunluk = kosu / "gunluk.csv"
    if not gunluk.exists():
        gunluk.write_text("tur,kayip," + ",".join(f"miou_{b},iou_zemin_{b}" for b in vals) + ",miou_ort,sure_dk\n")
    print(f"çıktı klasörü: {kosu}", flush=True)
    print(f"{a.tur} tur x {adim_tur} adım (batch {a.batch}); torch iş parçacığı {torch.get_num_threads()}", flush=True)

    def hepsini_dogrula():
        sonuc, tahmin = {}, {}
        for b, (n_, i_, m_) in vals.items():
            (iou, miou, _), p = dogrula(torch, model, n_, i_, m_, 16)
            sonuc[b], tahmin[b] = (iou, miou), p
        return sonuc, tahmin, float(np.mean([v[1] for v in sonuc.values()]))

    def yaz(sonuc):
        return " | ".join(f"{b}: mIoU {m * 100:.1f}% [engel {i[0] * 100:.1f}, zemin {i[1] * 100:.1f}]"
                          for b, (i, m) in sonuc.items())

    if bas_tur == 0:
        sonuc, _, ort = hepsini_dogrula()
        print(f"başlangıç doğrulama: {yaz(sonuc)} | ortalama {ort * 100:.1f}%", flush=True)

    sec = {b: np.linspace(0, len(v[0]) - 1, 2).astype(int) for b, v in vals.items()}  # önizleme kareleri
    model.train()
    for tur in range(bas_tur, a.tur):
        t_tur = time.time()
        perm = rng.permutation(len(tr_n))
        kayiplar = []
        t0 = time.time()
        n_adim = 15 if a.deneme else adim_tur
        for k in range(n_adim):
            idx = perm[k * a.batch:(k + 1) * a.batch]
            pairs = [artir(tr_im[i], tr_m[i], rng) for i in idx]
            x = to_tensor(torch, [p[0] for p in pairs])
            y = torch.from_numpy(np.stack([p[1] for p in pairs]).astype(np.int64))
            out = model([x])
            out = out[0] if isinstance(out, (list, tuple)) else out
            loss = torch.nn.functional.cross_entropy(out, y, ignore_index=255)
            opt.zero_grad()
            loss.backward()
            opt.step()
            if not a.deneme:
                sched.step()
            kayiplar.append(loss.item())
            if (k + 1) % a.yazdir == 0 or k + 1 == n_adim:
                hiz = (time.time() - t0) / (k + 1)
                kalan = hiz * (n_adim - k - 1) + (0 if a.deneme else hiz * n_adim * (a.tur - tur - 1))
                print(f"tur {tur + 1}/{a.tur} adım {k + 1}/{n_adim}  kayıp {np.mean(kayiplar[-a.yazdir:]):.4f}  "
                      f"{hiz:.2f} sn/adım  lr {opt.param_groups[0]['lr']:.2e}  kalan ~{kalan / 60:.0f} dk", flush=True)

        sonuc, tahmin, ort = hepsini_dogrula()
        dk = (time.time() - t_tur) / 60
        iyi = ort > en_iyi
        print(f"== tur {tur + 1} bitti ({dk:.1f} dk): kayıp {np.mean(kayiplar):.4f} | {yaz(sonuc)} | ortalama "
              f"{ort * 100:.1f}%" + ("  <- en iyi, kaydedildi" if iyi else ""), flush=True)
        with open(gunluk, "a") as f:
            f.write(f"{tur + 1},{np.mean(kayiplar):.5f}," + ",".join(f"{m:.5f},{i[1]:.5f}" for i, m in sonuc.values())
                    + f",{ort:.5f},{dk:.2f}\n")
        onizleme(np.concatenate([vals[b][1][sec[b]] for b in vals]), np.concatenate([vals[b][2][sec[b]] for b in vals]),
                 np.concatenate([tahmin[b][sec[b]] for b in vals]), kosu / "onizleme" / f"tur_{tur + 1:02d}.jpg")
        if iyi:
            en_iyi = ort
            torch.save({"model": model.state_dict(), "tur": tur, "miou": ort,
                        "dogrulama": {b: m for b, (_, m) in sonuc.items()}}, kosu / "en_iyi.pth")
        torch.save({"model": model.state_dict(), "opt": opt.state_dict(), "sched": sched.state_dict(),
                    "tur": tur, "en_iyi": en_iyi}, kosu / "son.pth")
        if a.deneme:
            break
    print(f"bitti. en iyi ortalama doğrulama mIoU {en_iyi * 100:.1f}%  ->  {kosu / 'en_iyi.pth'}", flush=True)


if __name__ == "__main__":
    os.environ.setdefault("PYTHONWARNINGS", "ignore")
    warnings.filterwarnings("ignore")
    main()
