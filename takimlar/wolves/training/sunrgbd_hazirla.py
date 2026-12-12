#!/usr/bin/env python3
"""SUN RGB-D (NYU kısmı HARİÇ, ~8900 kare) → KROKİ iki sınıflı veri seti.

Kaynak: https://rgbd.cs.princeton.edu/ (SUNRGBD.zip + SUNRGBDtoolbox.zip, 12 Ara 2026 indirildi). Lisans metni yok;
atıf istenir: Song, Lichtenberg, Xiao, "SUN RGB-D", CVPR 2015 + NYU v2 (ECCV 2012) + B3DO (ICCV-W 2011) + SUN3D (ICCV 2013).
NYU kısmı (kv1/NYUdata) alınmaz: zaten egitim_nyu/dogrulama_nyu'da var, ayrıca NYU test kareleri eğitime sızmasın.

Etiket: her kare klasöründeki seg.mat → seglabel (0 = etiketsiz) karenin kendi `names` listesine indis (serbest sözcük,
37 sınıfa değil). Eşleme isimle:
  ZEMIN (floor, floor_mat, rug/carpet, mat/doormat, ...) → 1;  etiketsiz → 255;  diğer → 0 engel.
  Halı/paspas zemin sayılır (NYU "floor mat" sınıfı da halıları içerir; robot üstünden geçer). Rulo halı engel.
  INSAN içeren kareler ATILIR (proje kuralı).
Görüntü ve maske 512x288'e KIRPMADAN ölçeklenir (kartla aynı geometri; veri_hazirla.py ile aynı).
Bölme: resmi SUN eğitim → egitim_sun; resmi SUN test'ten sabit tohumla --dogrulama-sayi kare → dogrulama_sun.

Ortam: ~/Projects/egitim-venv (scipy).  Çıktı (repo DIŞINDA): <cikis>/{egitim_sun,dogrulama_sun}/{goruntuler,maskeler}
"""
import argparse
import csv
import json
from pathlib import Path

import cv2
import numpy as np
import scipy.io as sio

W, H = 512, 288
ZEMIN = {"floor", "floor_mat", "floor_mats", "dark_floor", "elevator_floor", "panalled_floor", "carpeted_flloor",
         "ground", "concrete_ground",
         "rug", "carpet", "carpets", "rug_or_carpet", "gray_carpet", "office_carpet", "carpet_area", "another_carpet",
         "throw_rug", "bath_rug", "bathrom_rug", "shower_rug", "yellow_rug", "play_rug",
         "mat", "doormat", "bath_mat", "play_mat", "kids_playmat", "colourful_mat"}
INSAN = {"person", "reflection_of_person", "image_of_man", "human_leg_and_foot", "person_leg", "little_kid",
         "human_beings", "person_taking_picture", "human_body", "background_person"}


def isimler(m):
    return [str(n[0]).lower().strip() if len(n) else "" for n in m["names"].ravel()]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--kaynak", default="~/Projects/veri/sunrgbd")
    ap.add_argument("--cikis", default="~/Projects/veri/kroki_seg")
    ap.add_argument("--dogrulama-sayi", type=int, default=600)
    ap.add_argument("--tohum", type=int, default=0)
    a = ap.parse_args()
    src, out = Path(a.kaynak).expanduser(), Path(a.cikis).expanduser()

    sp = sio.loadmat(src / "SUNRGBDtoolbox/traintestSUNRGBD/allsplit.mat")
    def anahtar(p):                                      # '/n/fs/.../SUNRGBD/kv2/kinect2data/xxx/' → 'kv2/kinect2data/xxx'
        p = str(p).rstrip("/")
        return p.split("/SUNRGBD/", 1)[1] if "/SUNRGBD/" in p else p
    egitim = {anahtar(p[0]) for p in sp["alltrain"].ravel()}
    test = {anahtar(p[0]) for p in sp["alltest"].ravel()}

    kareler = sorted(p.parent for p in (src / "SUNRGBD").rglob("seg.mat") if "NYUdata" not in p.parts)
    bolum_of = {}
    test_adaylar = []
    for d in kareler:
        k = str(d.relative_to(src / "SUNRGBD"))
        if k in egitim:
            bolum_of[d] = "egitim_sun"
        elif k in test:
            test_adaylar.append(d)
    rng = np.random.default_rng(a.tohum)
    for i in rng.permutation(len(test_adaylar))[:a.dogrulama_sayi]:
        bolum_of[test_adaylar[i]] = "dogrulama_sun"
    print(f"{len(kareler)} kare (NYU hariç) | eğitim {sum(v == 'egitim_sun' for v in bolum_of.values())} | "
          f"doğrulama {sum(v == 'dogrulama_sun' for v in bolum_of.values())} | test adayı {len(test_adaylar)} | "
          f"bölmede bulunmayan {len(kareler) - sum(v == 'egitim_sun' for v in bolum_of.values()) - len(test_adaylar)}",
          flush=True)

    ozet = {}
    for bolum in ("egitim_sun", "dogrulama_sun"):
        (out / bolum / "goruntuler").mkdir(parents=True, exist_ok=True)
        (out / bolum / "maskeler").mkdir(parents=True, exist_ok=True)
        ozet[bolum] = {"kare": 0, "insan_nedeniyle_atilan": 0, "zeminsiz": 0, "say": np.zeros(3, np.int64)}
    satirlar = {b: [] for b in ozet}
    for n, (d, bolum) in enumerate(sorted(bolum_of.items())):
        m = sio.loadmat(d / "seg.mat")
        ad = isimler(m)
        lab = m["seglabel"]
        mevcut = {ad[i - 1] for i in np.unique(lab) if 0 < i <= len(ad)}
        if mevcut & INSAN:
            ozet[bolum]["insan_nedeniyle_atilan"] += 1
            continue
        imler = sorted((d / "image").glob("*.jpg"))
        if not imler:
            continue
        bgr = cv2.imread(str(imler[0]))
        if bgr is None or bgr.shape[:2] != lab.shape:
            continue
        zemin_idx = [i + 1 for i, s in enumerate(ad) if s in ZEMIN]
        mk = np.zeros(lab.shape, np.uint8)
        mk[np.isin(lab, zemin_idx)] = 1
        mk[lab == 0] = 255
        if not (mk == 1).any():
            ozet[bolum]["zeminsiz"] += 1                 # zeminsiz kare de tutulur (engel örneği)
        g = cv2.resize(bgr, (W, H), interpolation=cv2.INTER_AREA)
        mk = cv2.resize(mk, (W, H), interpolation=cv2.INTER_NEAREST)
        isim = "sun_" + str(d.relative_to(src / "SUNRGBD")).replace("/", "_") + ".png"
        cv2.imwrite(str(out / bolum / "goruntuler" / isim), g)
        cv2.imwrite(str(out / bolum / "maskeler" / isim), mk)
        ozet[bolum]["kare"] += 1
        ozet[bolum]["say"] += [(mk == 1).sum(), (mk == 0).sum(), (mk == 255).sum()]
        satirlar[bolum].append({"dosya": isim, "dizi": d.parts[-3] if len(d.parts) > 3 else "", "damga": d.name})
        if n % 1000 == 0:
            print(f"  {n}/{len(bolum_of)}", flush=True)

    for b, o in ozet.items():
        with open(out / b / "liste.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=["dosya", "dizi", "damga"])
            w.writeheader()
            w.writerows(satirlar[b])
    son = {}
    for b, o in ozet.items():
        s = o.pop("say")
        pr = s / max(1, s.sum())
        son[b] = {**o, "zemin": round(float(pr[0]), 4), "engel": round(float(pr[1]), 4), "yok": round(float(pr[2]), 4)}
        print(b, son[b], flush=True)
    (out / "ozet_sun.json").write_text(json.dumps(son, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
