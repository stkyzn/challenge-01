#!/usr/bin/env python3
"""Geometri denetimini gerçek veride ölçer: model maskesi + optik akış + düzlem akışı artığı, etiketlerle karşılaştırma.

Veri: etiketli ardışık kareler (goruntuler/<zaman>.png, maskeler/<zaman>.png; ör. ~/Projects/veri/test_tum/fr1_floor).
Akış: kartta DMPAC-DOF; burada (kartsız) OpenCV DIS akışı onun yerine geçer. Artık, C7x'e derlenen geo.onnx grafiğiyle
(aynı ONNX, burada CPU'da) hesaplanır; 8 parametre model "zemin" dediği hücrelerde sağlam en küçük kareler ile kestirilir.

Çelişki kuralları (128x72 hücre ızgarası):
  sahte zemin şüphesi : model zemin  ve  artık > t_abs + t_rel·|beklenen akış|
  sahte engel şüphesi : model engel  ve  artık < t_abs + t_rel·|beklenen akış|  ve  |beklenen akış| > m_min (yeterli paralaks)

    ~/Projects/egitim-venv/bin/python gercek_dogrula.py ~/Projects/veri/test_tum/fr1_floor --atla 455:530
"""
import argparse, os, sys
import numpy as np, cv2, onnxruntime as rt

D = os.path.dirname(os.path.abspath(__file__))
KOK = os.path.abspath(os.path.join(D, "..", ".."))
B = np.load(os.path.join(D, "B.npy"))[0]                     # 16 x 72 x 128
H, W = B.shape[1:]
A = np.concatenate([B[:8].reshape(8, -1).T, B[8:].reshape(8, -1).T], 0)   # (2N x 8): [u; v]


def kestir(F, maske, tur=4):
    """Zemin hücrelerinde 8 parametre (IRLS benzeri: her turda büyük artıklı hücreler atılır)."""
    y = np.concatenate([F[0].ravel(), F[1].ravel()])
    sec = np.concatenate([maske.ravel(), maske.ravel()])
    a = None
    for _ in range(tur):
        if sec.sum() < 200:
            return None
        a, *_ = np.linalg.lstsq(A[sec], y[sec], rcond=None)
        r = np.abs(A @ a - y).reshape(2, -1).sum(0)
        esik = max(3.0 * np.median(r[maske.ravel()]), 0.3)
        ic = maske.ravel() & (r < esik)
        sec = np.concatenate([ic, ic])
    return a.astype(np.float32)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("veri")
    ap.add_argument("--onnx", default=os.path.join(KOK, "model", "kroki_seg.onnx"))
    ap.add_argument("--atla", default="", help="atlanacak kare aralığı (sıra numarası) a:b, ör. insanlı kareler")
    ap.add_argument("--t-abs", type=float, default=0.6)
    ap.add_argument("--t-rel", type=float, default=0.35)
    ap.add_argument("--m-min", type=float, default=1.5)
    ap.add_argument("--max-dt", type=float, default=0.1)
    ap.add_argument("--ornek-yaz", default="", help="birkaç örnek görseli bu klasöre yaz")
    a = ap.parse_args()

    fs = sorted(os.listdir(os.path.join(a.veri, "goruntuler")))
    atla = set()
    if a.atla:
        s, e = map(int, a.atla.split(":")); atla = set(range(s, e + 1))
    seg = rt.InferenceSession(a.onnx, providers=["CPUExecutionProvider"])
    gi = seg.get_inputs()[0].name; mh, mw = seg.get_inputs()[0].shape[2:]
    geo = rt.InferenceSession(os.path.join(D, "geo.onnx"), providers=["CPUExecutionProvider"])
    dis = cv2.DISOpticalFlow_create(cv2.DISOPTICAL_FLOW_PRESET_MEDIUM)

    say = dict(kare=0, gecerli=0, ff_hata=0, ff_bayrak=0, ff_dogru=0, fo_hata=0, fo_bayrak=0, fo_dogru=0)
    conf0 = np.zeros((2, 2), np.int64); conf1 = np.zeros((2, 2), np.int64)   # model / güvenli düzeltme (yalnız sahte zemin)
    conf2 = np.zeros((2, 2), np.int64)                                         # iki yönde düzeltme
    yazilan = 0
    onceki = None
    for k, f in enumerate(fs):
        if k in atla:
            onceki = None; continue
        bgr = cv2.imread(os.path.join(a.veri, "goruntuler", f))
        gri = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        t = float(os.path.splitext(f)[0])
        if onceki is None or t - onceki[0] > a.max_dt:
            onceki = (t, gri); continue
        x = cv2.resize(bgr, (mw, mh), interpolation=cv2.INTER_AREA)[:, :, ::-1].transpose(2, 0, 1)[None]
        p = seg.run(None, {gi: np.ascontiguousarray(x)})[0].reshape(mh, mw).astype(np.uint8)
        gt = cv2.imread(os.path.join(a.veri, "maskeler", f), cv2.IMREAD_UNCHANGED)
        akis = dis.calc(gri, onceki[1], None)                    # şimdiki kare pikselinde, önceki kareye kayma
        onceki = (t, gri)
        say["kare"] += 1
        s = gri.shape[1] / W
        F = (cv2.resize(akis, (W, H), interpolation=cv2.INTER_AREA) / s).transpose(2, 0, 1).astype(np.float32)
        pz = cv2.resize(p, (W, H), interpolation=cv2.INTER_NEAREST) == 1
        g = cv2.resize(gt, (W, H), interpolation=cv2.INTER_NEAREST)
        par = kestir(F, pz)
        if par is None:
            continue
        r = geo.run(None, {"F": F[None], "P": par.reshape(1, 8, 1, 1)})[0][0, 0]
        r = cv2.medianBlur(r.astype(np.float32), 3)
        bek = np.abs(np.tensordot(par, B[:8], 1)) + np.abs(np.tensordot(par, B[8:], 1))
        if np.median(bek[pz]) < 0.3:                               # robot neredeyse duruyor: paralaks yok, denetim kapalı
            continue
        say["gecerli"] += 1
        esik = a.t_abs + a.t_rel * bek
        ff = pz & (r > esik)
        fo = (~pz) & (r < esik) & (bek > a.m_min)
        v = g != 255; ge = (g == 0) & v; gz = (g == 1) & v
        say["ff_hata"] += int((pz & ge).sum()); say["ff_bayrak"] += int((ff & v).sum()); say["ff_dogru"] += int((ff & ge).sum())
        say["fo_hata"] += int((~pz & gz).sum()); say["fo_bayrak"] += int((fo & v).sum()); say["fo_dogru"] += int((fo & gz).sum())
        tah0 = pz.astype(int); tah1 = np.where(ff, 0, tah0); tah2 = np.where(fo, 1, tah1)
        for c, tah in ((conf0, tah0), (conf1, tah1), (conf2, tah2)):
            np.add.at(c, (g[v].astype(int), tah[v]), 1)
        if a.ornek_yaz and yazilan < 6 and (ff & ge).sum() > 30:
            os.makedirs(a.ornek_yaz, exist_ok=True)
            kucuk = cv2.resize(bgr, (W * 3, H * 3))
            def renk(m, c):
                im = kucuk.copy(); im[cv2.resize(m.astype(np.uint8), (W * 3, H * 3), interpolation=cv2.INTER_NEAREST) > 0] = c
                return cv2.addWeighted(kucuk, 0.5, im, 0.5, 0)
            rr = cv2.applyColorMap(np.clip(cv2.resize(r / (esik * 2), (W * 3, H * 3)) * 255, 0, 255).astype(np.uint8), cv2.COLORMAP_JET)
            panel = np.hstack([renk(pz, (0, 200, 0)), rr, renk(ff, (0, 0, 255)), renk(pz & ge, (0, 255, 255))])
            for i, ad in enumerate(["model: zemin", "artik (C7x grafigi)", "supheli sahte zemin", "gercek sahte zemin"]):
                cv2.putText(panel, ad, (5 + i * W * 3, 18), 0, 0.55, (255, 255, 255), 2)
            cv2.imwrite(os.path.join(a.ornek_yaz, f"ornek_{yazilan}.jpg"), panel); yazilan += 1

    def miou(c):
        tp = np.diag(c); u = c.sum(0) + c.sum(1) - tp; return float(np.mean(tp / np.maximum(u, 1)))
    def tehlikeli(c):                       # engel hücrelerinin zemin sanılan payı
        return float(c[0, 1] / max(c[0].sum(), 1))
    def kacan(c):
        return float(c[1, 0] / max(c[1].sum(), 1))
    print(f"kare çifti {say['kare']}, denetim açık {say['gecerli']} (128x72 hücre; t_abs {a.t_abs}, t_rel {a.t_rel}, m_min {a.m_min})")
    print(f"sahte zemin (tehlikeli): hata hücresi {say['ff_hata']}, işaretlenen {say['ff_bayrak']}, "
          f"yakalama {say['ff_dogru'] / max(say['ff_hata'], 1):.1%}, isabet {say['ff_dogru'] / max(say['ff_bayrak'], 1):.1%}")
    print(f"sahte engel (kaçan zemin): hata hücresi {say['fo_hata']}, işaretlenen {say['fo_bayrak']}, "
          f"yakalama {say['fo_dogru'] / max(say['fo_hata'], 1):.1%}, isabet {say['fo_dogru'] / max(say['fo_bayrak'], 1):.1%}")
    for ad, c in (("yalnız model", conf0), ("+ sahte zemin düzeltmesi", conf1), ("+ iki yönde düzeltme", conf2)):
        print(f"{ad:26s} mIoU {miou(c):.4f} | tehlikeli {tehlikeli(c):.2%} | kaçan {kacan(c):.2%}")


if __name__ == "__main__":
    sys.exit(main())
