#!/usr/bin/env python3
"""Kendi çekimlerimizden (telefon / USB kamera videosu) etiketli zemin verisi: test seti ve ince ayar için.

Akış (mekân = bir oda/koridor; aynı mekân hem eğitimde hem testte OLMAZ, `paketle` bunu denetler):
  1. cikar   : video → her --aralik saniyede bir kare (bulanıklar atlanır) → model ön etiketi (0 engel, 1 zemin)
               <kok>/<mekan>/{goruntuler/*.jpg, maskeler/*.png, kontrol/*.jpg}
  2. duzelt  : ön etiketleri elle düzelt (OpenCV penceresi, PC'de). Kaydedilen kare duzeltildi.txt'ye girer.
  3. paketle : yalnızca düzeltilmiş kareler →
               --hedef test   : takimlar/wolves/test-seti/ (görüntü özgün boyutta, siniflar.txt)
               --hedef egitim : <veri>/egitim_kendi | dogrulama_kendi (512x288, train_seg.py --egitim ile verilir)
               Mekân ↔ bölüm kaydı <kok>/bolumler.json'da tutulur; çakışma varsa durur.

Maske değerleri: 0 engel, 1 zemin, 255 yok sayılır (docs/KROKI_TALIMATLAR.md bölüm 4).
Görüntülerde insan olmamalı (şartname md. 8): cikar'dan sonra kontrol/ klasörüne göz at, insan olan kareyi sil.

Örnek (PC, ~/Projects/egitim-venv):
  python training/video_etiketle.py cikar   --video ~/Projects/videolar/kendi/mutfak.mp4 --mekan mutfak
  python training/video_etiketle.py duzelt  --mekan mutfak
  python training/video_etiketle.py paketle --hedef test --mekanlar mutfak koridor2
  python training/video_etiketle.py paketle --hedef egitim --mekanlar salon yatak --dogrulama yatak

duzelt tuşları: sol sürükle = fırça; 1 zemin · 0 engel · 9 yok say (fırça sınıfı); [ ] fırça boyu;
  sağ tık = tıklanan bölgeyi (aynı sınıflı bağlı alan) fırça sınıfıyla doldur; z geri al; r ön etikete dön;
  t maske göster/gizle; boşluk/n kaydet + sonraki; p önceki; x kareyi at (siler); q kaydet + çık.
"""
import argparse
import json
import shutil
import sys
from pathlib import Path

import cv2
import numpy as np

KOK = Path(__file__).resolve().parents[1]
W, H = 512, 288
SINIFLAR = ["engel", "zemin"]
RENK = {0: (40, 40, 220), 1: (60, 200, 60), 255: (160, 160, 160)}   # BGR


def kaplama(bgr, m, alfa=0.45):
    renk = np.zeros_like(bgr)
    for k, c in RENK.items():
        renk[m == k] = c
    return cv2.addWeighted(bgr, 1 - alfa, renk, alfa, 0)


# ---------------------------------------------------------------- cikar
def cikar(a):
    import onnxruntime as rt
    vid = Path(a.video).expanduser()
    hedef = Path(a.kok).expanduser() / a.mekan
    for d in ("goruntuler", "maskeler", "kontrol"):
        (hedef / d).mkdir(parents=True, exist_ok=True)
    sess = rt.InferenceSession(str(Path(a.onnx).expanduser()), providers=["CPUExecutionProvider"])
    giris = sess.get_inputs()[0].name

    cap = cv2.VideoCapture(str(vid))
    if not cap.isOpened():
        sys.exit(f"HATA: video açılamadı: {vid}")
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    adim = max(1, round(a.aralik * fps))
    yaz = atla = i = 0
    while True:
        ok = cap.grab()
        if not ok:
            break
        if i % adim == 0:
            ok, bgr = cap.retrieve()
            if ok:
                if a.genislik and bgr.shape[1] > a.genislik:
                    y = round(bgr.shape[0] * a.genislik / bgr.shape[1])
                    bgr = cv2.resize(bgr, (a.genislik, y), interpolation=cv2.INTER_AREA)
                keskin = cv2.Laplacian(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), cv2.CV_64F).var()
                if keskin < a.bulaniklik:
                    atla += 1
                else:
                    x = cv2.resize(bgr, (W, H), interpolation=cv2.INTER_AREA)[:, :, ::-1].transpose(2, 0, 1)[None]
                    p = sess.run(None, {giris: np.ascontiguousarray(x)})[0].reshape(H, W).astype(np.uint8)
                    m = cv2.resize(p, (bgr.shape[1], bgr.shape[0]), interpolation=cv2.INTER_NEAREST)
                    ad = f"{a.mekan}_{vid.stem}_{round(i / fps * 1000):07d}"
                    cv2.imwrite(str(hedef / "goruntuler" / f"{ad}.jpg"), bgr, [cv2.IMWRITE_JPEG_QUALITY, 95])
                    cv2.imwrite(str(hedef / "maskeler" / f"{ad}.png"), m)
                    cv2.imwrite(str(hedef / "kontrol" / f"{ad}.jpg"), kaplama(bgr, m))
                    yaz += 1
        i += 1
    cap.release()
    print(f"{vid.name}: {i} kare, {fps:.1f} fps → {yaz} kare yazıldı, {atla} bulanık atlandı → {hedef}")
    print("Şimdi kontrol/ klasörüne bak (insan olan kareyi sil), sonra: duzelt --mekan", a.mekan)


# ---------------------------------------------------------------- duzelt
def duzelt(a):
    d = Path(a.kok).expanduser() / a.mekan
    resimler = sorted((d / "goruntuler").glob("*.jpg"))
    if not resimler:
        sys.exit(f"HATA: {d}/goruntuler boş (önce cikar)")
    kayit = d / "duzeltildi.txt"
    bitti = set(kayit.read_text().split()) if kayit.is_file() else set()
    j = next((k for k, p in enumerate(resimler) if p.stem not in bitti), 0)
    durum = {"sinif": 1, "firca": 25, "ciz": False, "goster": True}
    pencere = "duzelt (1 zemin, 0 engel, 9 yok say, [ ] firca, sag tik doldur, z geri, bosluk kaydet)"
    cv2.namedWindow(pencere, cv2.WINDOW_NORMAL)

    def yukle(k):
        p = resimler[k]
        return cv2.imread(str(p)), cv2.imread(str(d / "maskeler" / f"{p.stem}.png"), cv2.IMREAD_UNCHANGED)

    bgr, m = yukle(j)
    gecmis = []

    def fare(ev, x, y, flags, _):
        nonlocal m
        if ev == cv2.EVENT_LBUTTONDOWN:
            gecmis.append(m.copy())
            durum["ciz"] = True
        elif ev == cv2.EVENT_LBUTTONUP:
            durum["ciz"] = False
        elif ev == cv2.EVENT_RBUTTONDOWN:
            gecmis.append(m.copy())
            n, lab = cv2.connectedComponents((m == m[y, x]).astype(np.uint8), connectivity=4)
            m[lab == lab[y, x]] = durum["sinif"]
        if durum["ciz"] and ev in (cv2.EVENT_LBUTTONDOWN, cv2.EVENT_MOUSEMOVE):
            cv2.circle(m, (x, y), durum["firca"], durum["sinif"], -1)

    cv2.setMouseCallback(pencere, fare)
    while True:
        g = kaplama(bgr, m) if durum["goster"] else bgr.copy()
        ad = {1: "ZEMIN", 0: "ENGEL", 255: "YOK SAY"}[durum["sinif"]]
        isaret = "duzeltildi" if resimler[j].stem in bitti else "on etiket"
        cv2.putText(g, f"{j + 1}/{len(resimler)} [{isaret}]  firca: {ad} {durum['firca']}px",
                    (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2, cv2.LINE_AA)
        cv2.imshow(pencere, g)
        t = cv2.waitKey(20) & 0xFF
        if t == 255:
            if cv2.getWindowProperty(pencere, cv2.WND_PROP_VISIBLE) < 1:
                break
            continue
        c = chr(t)
        if c in "109":
            durum["sinif"] = {"1": 1, "0": 0, "9": 255}[c]
        elif c == "[":
            durum["firca"] = max(2, durum["firca"] - 5)
        elif c == "]":
            durum["firca"] += 5
        elif c == "z" and gecmis:
            m = gecmis.pop()
        elif c == "r":
            gecmis.append(m.copy())
            m = yukle(j)[1]
        elif c == "t":
            durum["goster"] = not durum["goster"]
        elif c in " nq":
            p = resimler[j]
            cv2.imwrite(str(d / "maskeler" / f"{p.stem}.png"), m)
            cv2.imwrite(str(d / "kontrol" / f"{p.stem}.jpg"), kaplama(bgr, m))
            bitti.add(p.stem)
            kayit.write_text("\n".join(sorted(bitti)) + "\n")
            if c == "q":
                break
            j = min(j + 1, len(resimler) - 1)
            bgr, m = yukle(j)
            gecmis.clear()
        elif c == "p":
            j = max(j - 1, 0)
            bgr, m = yukle(j)
            gecmis.clear()
        elif c == "x":
            p = resimler.pop(j)
            for f in (p, d / "maskeler" / f"{p.stem}.png", d / "kontrol" / f"{p.stem}.jpg"):
                f.unlink(missing_ok=True)
            bitti.discard(p.stem)
            kayit.write_text("\n".join(sorted(bitti)) + "\n")
            if not resimler:
                break
            j = min(j, len(resimler) - 1)
            bgr, m = yukle(j)
            gecmis.clear()
    cv2.destroyAllWindows()
    print(f"{a.mekan}: {len(bitti)}/{len(resimler)} kare düzeltildi")


# ---------------------------------------------------------------- paketle
def paketle(a):
    kok = Path(a.kok).expanduser()
    bolum_yol = kok / "bolumler.json"
    bolumler = json.loads(bolum_yol.read_text()) if bolum_yol.is_file() else {}
    dogr = set(a.dogrulama or [])
    if dogr - set(a.mekanlar):
        sys.exit(f"HATA: --dogrulama {sorted(dogr - set(a.mekanlar))} --mekanlar içinde değil")
    yeni = {mk: ("test" if a.hedef == "test" else ("dogrulama" if mk in dogr else "egitim")) for mk in a.mekanlar}
    for mk, b in yeni.items():
        eski = bolumler.get(mk)
        if eski and (eski == "test") != (b == "test"):
            sys.exit(f"HATA: '{mk}' daha önce '{eski}' bölümüne konmuş; test mekânı eğitimde kullanılamaz "
                     "(ve tersi). Gerekirse bolumler.json'u bilerek düzelt.")

    if a.hedef == "test":
        out = KOK / "test-seti"
        for d in ("goruntuler", "maskeler"):
            (out / d).mkdir(parents=True, exist_ok=True)
        (out / "siniflar.txt").write_text("\n".join(SINIFLAR) + "\n", encoding="utf-8")
    else:
        veri = Path(a.veri).expanduser()

    say = {}
    for mk, b in yeni.items():
        d = kok / mk
        kayit = d / "duzeltildi.txt"
        adlar = sorted(kayit.read_text().split()) if kayit.is_file() else []
        if not adlar:
            sys.exit(f"HATA: {mk}: düzeltilmiş kare yok (önce duzelt). Ön etiketler doğrudan paketlenmez.")
        if b != "test":
            out = veri / f"{b}_kendi"
            for s in ("goruntuler", "maskeler"):
                (out / s).mkdir(parents=True, exist_ok=True)
        for ad in adlar:
            im, mk_yol = d / "goruntuler" / f"{ad}.jpg", d / "maskeler" / f"{ad}.png"
            if b == "test":
                shutil.copy2(im, out / "goruntuler" / im.name)
                shutil.copy2(mk_yol, out / "maskeler" / mk_yol.name)
            else:
                bgr = cv2.resize(cv2.imread(str(im)), (W, H), interpolation=cv2.INTER_AREA)
                m = cv2.resize(cv2.imread(str(mk_yol), cv2.IMREAD_UNCHANGED), (W, H), interpolation=cv2.INTER_NEAREST)
                cv2.imwrite(str(out / "goruntuler" / f"{ad}.png"), bgr)
                cv2.imwrite(str(out / "maskeler" / f"{ad}.png"), m)
        say[mk] = (b, len(adlar))
        bolumler[mk] = b
    bolum_yol.write_text(json.dumps(bolumler, ensure_ascii=False, indent=2) + "\n")
    for mk, (b, n) in say.items():
        print(f"{mk:15s} → {b:10s} {n} kare")
    if a.hedef == "egitim":
        print("İnce ayar: train_seg.py --egitim egitim egitim_nyu egitim_kendi "
              "--dogrulama dogrulama dogrulama_nyu dogrulama_kendi --baslangic .../en_iyi.pth")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--kok", default="~/Projects/veri/kendi_cekim", help="çalışma klasörü (repo dışı)")
    alt = ap.add_subparsers(dest="komut", required=True)
    c = alt.add_parser("cikar")
    c.add_argument("--video", required=True)
    c.add_argument("--mekan", required=True, help="oda/koridor adı (boşluksuz), ör. mutfak, koridor2")
    c.add_argument("--aralik", type=float, default=1.0, help="kaç saniyede bir kare")
    c.add_argument("--genislik", type=int, default=960, help="kareler bu genişliğe küçültülür (0: özgün)")
    c.add_argument("--bulaniklik", type=float, default=40.0, help="Laplace varyansı eşiği; altı atlanır")
    c.add_argument("--onnx", default=str(KOK / "model" / "kroki_seg.onnx"))
    dz = alt.add_parser("duzelt")
    dz.add_argument("--mekan", required=True)
    p = alt.add_parser("paketle")
    p.add_argument("--hedef", choices=["test", "egitim"], required=True)
    p.add_argument("--mekanlar", nargs="+", required=True)
    p.add_argument("--dogrulama", nargs="*", help="(egitim) doğrulamaya ayrılacak mekânlar")
    p.add_argument("--veri", default="~/Projects/veri/kroki_seg", help="(egitim) train_seg.py --veri kökü")
    a = ap.parse_args()
    {"cikar": cikar, "duzelt": duzelt, "paketle": paketle}[a.komut](a)


if __name__ == "__main__":
    main()
