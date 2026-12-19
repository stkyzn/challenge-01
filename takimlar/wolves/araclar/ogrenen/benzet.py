#!/usr/bin/env python3
"""Çalışırken öğrenen model — çevrimdışı kanıt, 2. adım: MCU R5F'te koşacak çevrimiçi öğrenmeyi birebir benzetir.

Öğrenilen: modelin son 1x1 başlığı (304 ağırlık + 1 sapma; zemin - engel logit farkı). Başlangıç = eğitilmiş başlık.
Sıra (önce-tahmin-sonra-öğren; dürüst ölçüm): kare t, o ana kadar öğrenilmiş ağırlıkla tahmin edilir; sonra kare t'nin
sahte etiketleriyle ağırlık güncellenir. Etiket (gt) yalnız ölçümde kullanılır.

Sahte etiket kaynakları (--etiket):
  geo    : düzlem akışı (kartta DOF + C7x): artık küçük + yeterli paralaks → zemin; artık büyük → engel
  kahin  : gerçek etiket (üst sınır; yalnız "son katman uyarlaması ne kadar kazandırabilir" sorusu için)
Güncelleme: lojistik kayıp, SGD, başlangıç ağırlığına L2 bağ (unutma/kayma freni), sınıf dengeli örnekleme.

    ~/Projects/egitim-venv/bin/python benzet.py /tmp/ogren/kare --etiket geo
"""
import argparse, glob, os, sys
import numpy as np, cv2

D0 = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(D0, "..", "..", "src"))
from kroki.ogrenen import PyOgrenici, nicemle   # noqa: E402

D = os.path.dirname(os.path.abspath(__file__))
KOK = os.path.abspath(os.path.join(D, "..", ".."))


def miou(c):
    tp = np.diag(c); u = c.sum(0) + c.sum(1) - tp
    return float(np.mean(tp / np.maximum(u, 1)))


def sahte_etiket(z, a, rng):
    """Hücre indisleri ve etiketleri (1 zemin, 0 engel). z: kare verisi."""
    r, bek, L = z["r"], z["bek"], z["L"]
    if a.etiket == "kahin":
        g = cv2.resize(z["gt"], (r.shape[1], r.shape[0]), interpolation=cv2.INTER_NEAREST).ravel()
        zem = np.flatnonzero(g == 1); eng = np.flatnonzero(g == 0)
    else:
        if np.isnan(r).all() or np.median(bek) < 0.3:
            return None
        esik = a.t_abs + a.t_rel * bek
        d = (L[1] - L[0])
        ok = ~np.isnan(r) & (bek > a.m_min)
        zem_m = ok & (r < a.alt * esik)
        eng_m = ok & (r > a.ust * esik)
        if a.uyum:                       # model ile geometrinin hemfikir olmadığı ama model kararsız olduğu hücreler
            zem_m &= d > -a.uyum
            eng_m &= d < a.uyum
        zem = np.flatnonzero(zem_m.ravel()); eng = np.flatnonzero(eng_m.ravel())
    if len(zem) < 5 or len(eng) < 5:
        return None
    if a.secim == "dengeli":
        zem = rng.choice(zem, min(a.ornek, len(zem)), replace=False)
        eng = rng.choice(eng, min(a.ornek, len(eng)), replace=False)
        return np.concatenate([zem, eng]), np.concatenate([np.ones(len(zem)), np.zeros(len(eng))])
    idx = np.concatenate([zem, eng]); y = np.concatenate([np.ones(len(zem)), np.zeros(len(eng))])
    if a.secim == "sinir":               # karar sınırına yakın hücreler (|d| küçük) öncelikli: kazanç orada
        d = np.abs((L[1] - L[0]).ravel()[idx])
        pr = np.exp(-d / a.sinir_tau); pr /= pr.sum()
        sec = rng.choice(len(idx), min(2 * a.ornek, len(idx)), replace=False, p=pr)
    else:                                # dogal: sınıf oranı korunur
        sec = rng.choice(len(idx), min(2 * a.ornek, len(idx)), replace=False)
    return idx[sec], y[sec]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("kare")
    ap.add_argument("--etiket", default="geo", choices=["geo", "kahin"])
    ap.add_argument("--ornek", type=int, default=64, help="kare başına sınıf başına örnek (R5F'e gidecek)")
    ap.add_argument("--oran", type=float, default=0.02, help="öğrenme oranı")
    ap.add_argument("--bag", type=float, default=0.01, help="başlangıç ağırlığına L2 bağ")
    ap.add_argument("--tur", type=int, default=1, help="kare başına SGD turu")
    ap.add_argument("--t-abs", type=float, default=0.6)
    ap.add_argument("--t-rel", type=float, default=0.35)
    ap.add_argument("--m-min", type=float, default=1.5)
    ap.add_argument("--alt", type=float, default=0.5)
    ap.add_argument("--ust", type=float, default=2.0)
    ap.add_argument("--uyum", type=float, default=0.0)
    ap.add_argument("--secim", default="dogal", choices=["dogal", "dengeli", "sinir"])
    ap.add_argument("--sinir-tau", type=float, default=2.0)
    ap.add_argument("--tampon", type=int, default=0, help="tekrar tamponu boyu (0: yok)")
    ap.add_argument("--eng-agirlik", type=float, default=1.0)
    ap.add_argument("--tohum", type=int, default=0)
    ap.add_argument("--r5f-kurali", action="store_true", help="src/kroki/ogrenen.PyOgrenici (R5F ile aynı: int8, izdüşüm)")
    ap.add_argument("--sinir", type=float, default=0.5, help="izdüşüm yarıçapı |w-w0| <= sinir·|w0| (--r5f-kurali)")
    ap.add_argument("--akis-yaz", default="", help="örnek akışını (R5F'e oynatmak için) npz'ye yaz")
    ap.add_argument("--agirlik-oku", default="", help="ağırlık yolunu dosyadan al (R5F'in ürettiği), öğrenme yapma")
    ap.add_argument("--bas", default="", help="yalnız ilk N kare (hızlı deneme)")
    a = ap.parse_args()

    rng = np.random.default_rng(a.tohum)
    from onnx import numpy_helper
    import onnx
    m = onnx.load(os.path.join(KOK, "model", "kroki_seg.onnx"))
    ini = {i.name: numpy_helper.to_array(i) for i in m.graph.initializer}
    Wh = ini["m.decoders.0.pred.1.0.weight"][:, :, 0, 0].astype(np.float64); bh = ini["m.decoders.0.pred.1.0.bias"].astype(np.float64)
    w0 = Wh[1] - Wh[0]; b0 = bh[1] - bh[0]
    w = w0.copy(); b = b0
    py = PyOgrenici(np.r_[w0, b0], a.oran, a.bag, a.sinir) if a.r5f_kurali else None
    akis = [] if a.akis_yaz else None
    okunan = np.load(a.agirlik_oku)["w"] if a.agirlik_oku else None
    dosyalar = sorted(glob.glob(os.path.join(a.kare, "*.npz")))
    if a.bas:
        dosyalar = dosyalar[: int(a.bas)]

    c0 = np.zeros((2, 2), np.int64); c1 = np.zeros((2, 2), np.int64)
    et_dogru = et_say = 0; guncel = 0; kayma = []
    TX, TY, yaz = [], [], 0
    yarim = len(dosyalar) // 2
    c1_son = np.zeros((2, 2), np.int64); c0_son = np.zeros((2, 2), np.int64)
    for i, f in enumerate(dosyalar):
        z = np.load(f)
        F = z["F"].astype(np.float32).reshape(304, -1)                  # 304 x 9216
        gt = z["gt"]; v = gt != 255
        h, wd = z["L"].shape[1:]
        for c, cs, ww, bb in ((c0, c0_son, w0, b0), (c1, c1_son, w, b)):
            dd = (ww @ F + bb).reshape(h, wd).astype(np.float32)
            up = cv2.resize(dd, (gt.shape[1], gt.shape[0]), interpolation=cv2.INTER_LINEAR)
            tah = (up > 0).astype(int)
            np.add.at(c, (gt[v].astype(int), tah[v]), 1)
            if i >= yarim:
                np.add.at(cs, (gt[v].astype(int), tah[v]), 1)
        et = sahte_etiket(z, a, rng)
        if et is not None:
            idx, y = et
            g = cv2.resize(gt, (wd, h), interpolation=cv2.INTER_NEAREST).ravel()[idx]
            gv = g != 255
            et_dogru += int((g[gv] == y[gv]).sum()); et_say += int(gv.sum())
            Xn = F[:, idx].T.astype(np.float64)                          # n x 304
            if a.tampon:                     # halka tampon (R5F belleğinde): yeni örnekler eskilerin yerine yazılır
                for xr, yr in zip(Xn, y):
                    if len(TX) < a.tampon:
                        TX.append(xr); TY.append(yr)
                    else:
                        TX[yaz % a.tampon] = xr; TY[yaz % a.tampon] = yr
                    yaz += 1
        if a.tampon and len(TX) >= 2 * a.ornek:
            sec = rng.choice(len(TX), 2 * a.ornek, replace=False)
            X = np.asarray([TX[j] for j in sec]); y = np.asarray([TY[j] for j in sec])
        elif et is not None and not a.tampon:
            X = Xn
        else:
            continue
        if a.r5f_kurali:                     # R5F firmware'inin birebir kuralı: int8 örnek, float32, izdüşüm
            q, ol = nicemle(X)
            if akis is not None:
                akis.append((q, ol, y.astype(np.uint8)))
            if okunan is not None:
                wb = okunan[guncel]
            else:
                wb = py.guncelle(q, ol, y)
            w = wb[:304].astype(np.float64); b = float(wb[304])
            guncel += 1
            kayma.append(np.linalg.norm(np.r_[w, b] - np.r_[w0, b0]) / np.linalg.norm(np.r_[w0, b0]))
            continue
        ag = np.where(y == 0, a.eng_agirlik, 1.0)                        # engel etiketine fazla ağırlık: güvenlik
        for _ in range(a.tur):
            s = X @ w + b
            p = 1.0 / (1.0 + np.exp(-np.clip(s, -30, 30)))
            gr = (p - y) * ag                                            # lojistik kaybın türevi
            w -= a.oran * (X.T @ gr / len(y) + a.bag * (w - w0))
            b -= a.oran * (gr.mean() + a.bag * (b - b0))
        guncel += 1
        kayma.append(np.linalg.norm(w - w0) / np.linalg.norm(w0))

    if akis is not None:
        np.savez_compressed(a.akis_yaz, q=np.array([x[0] for x in akis], dtype=object), olcek=np.array([x[1] for x in akis], dtype=object),
                            y=np.array([x[2] for x in akis], dtype=object), w0=np.r_[w0, b0].astype(np.float32),
                            oran=a.oran, bag=a.bag, sinir=a.sinir, allow_pickle=True)
        print(f"örnek akışı yazıldı: {a.akis_yaz} ({len(akis)} güncelleme)")
    print(f"etiket={a.etiket} kare={len(dosyalar)} guncelleme={guncel} etiket isabeti={et_dogru / max(et_say, 1):.3f} "
          f"(n={et_say}) | oran={a.oran} bag={a.bag} ornek={a.ornek} secim={a.secim} tampon={a.tampon} engw={a.eng_agirlik} mmin={a.m_min} tur={a.tur} alt={a.alt} ust={a.ust} uyum={a.uyum}")
    print(f"  tüm dizi  : model mIoU {miou(c0):.4f} → öğrenen {miou(c1):.4f}  (Δ {miou(c1) - miou(c0):+.4f})")
    print(f"  ikinci yarı: model mIoU {miou(c0_son):.4f} → öğrenen {miou(c1_son):.4f}  (Δ {miou(c1_son) - miou(c0_son):+.4f})")
    print(f"  ağırlık kayması |w-w0|/|w0|: son {kayma[-1] if kayma else 0:.3f}, en çok {max(kayma) if kayma else 0:.3f}")
    def teh(c):
        return c[0, 1] / max(c[0].sum(), 1)
    print(f"  tehlikeli (engel→zemin): model {teh(c0):.2%} → öğrenen {teh(c1):.2%}")


if __name__ == "__main__":
    sys.exit(main())
