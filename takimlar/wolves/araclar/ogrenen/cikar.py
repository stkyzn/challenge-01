#!/usr/bin/env python3
"""Çalışırken öğrenen model — çevrimdışı kanıt, 1. adım: her kare çifti için öğrenmeye gereken her şeyi diske yazar.

Kare başına (ardışık sırada, kartta da aynı sırayla gelir):
  F    : son katmana giren özellikler (304 x 72 x 128, float16) — kartta C7x/TIDL'in ikinci çıktısı
  L    : modelin kendi logitleri (2 x 72 x 128)
  r,bek: düzlem akışı artığı ve beklenen zemin akışı (72 x 128) — kartta DMPAC-DOF + C7x geo grafiği
  gt   : etiket (288 x 512) — YALNIZ ölçüm için; öğrenme bunu asla görmez

Akış kartta DMPAC-DOF'tan gelir; burada (kartsız) OpenCV DIS akışı onun yerine geçer (gercek_dogrula.py ile aynı).

    ~/Projects/egitim-venv/bin/python cikar.py ~/Projects/veri/test_tum/fr1_floor --atla 455:530 --cikti /tmp/ogren
"""
import argparse, os, sys
import numpy as np, cv2, onnx, onnxruntime as rt
from onnx import helper

D = os.path.dirname(os.path.abspath(__file__))
KOK = os.path.abspath(os.path.join(D, "..", ".."))
sys.path.insert(0, os.path.join(KOK, "araclar", "c7x_geometri"))
from gercek_dogrula import B, H, W, kestir   # noqa: E402

OZ = "/m/decoders.0/pred/pred.0/pred.0.0/Conv_output_0"     # son 1x1 başlığın girdisi (304 kanal)
LG = "/m/decoders.0/pred/pred.1/pred.1.0/Conv_output_0"     # başlığın çıktısı (2 sınıf logiti)


def ozellikli_model(yol):
    m = onnx.load(yol)
    m.graph.output.extend([helper.make_tensor_value_info(OZ, 1, None), helper.make_tensor_value_info(LG, 1, None)])
    return rt.InferenceSession(m.SerializeToString(), providers=["CPUExecutionProvider"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("veri")
    ap.add_argument("--onnx", default=os.path.join(KOK, "model", "kroki_seg.onnx"))
    ap.add_argument("--atla", default="")
    ap.add_argument("--max-dt", type=float, default=0.1)
    ap.add_argument("--cikti", required=True)
    a = ap.parse_args()
    os.makedirs(a.cikti, exist_ok=True)

    fs = sorted(os.listdir(os.path.join(a.veri, "goruntuler")))
    atla = set()
    if a.atla:
        s, e = map(int, a.atla.split(":")); atla = set(range(s, e + 1))
    seg = ozellikli_model(a.onnx)
    gi = seg.get_inputs()[0].name; mh, mw = seg.get_inputs()[0].shape[2:]
    geo = rt.InferenceSession(os.path.join(KOK, "araclar", "c7x_geometri", "geo.onnx"), providers=["CPUExecutionProvider"])
    dis = cv2.DISOpticalFlow_create(cv2.DISOPTICAL_FLOW_PRESET_MEDIUM)

    onceki = None; n = 0
    for k, f in enumerate(fs):
        if k in atla:
            onceki = None; continue
        bgr = cv2.imread(os.path.join(a.veri, "goruntuler", f))
        gri = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        t = float(os.path.splitext(f)[0])
        yeni_parca = onceki is None or t - onceki[0] > a.max_dt
        x = cv2.resize(bgr, (mw, mh), interpolation=cv2.INTER_AREA)[:, :, ::-1].transpose(2, 0, 1)[None]
        _, Fz, Lg = seg.run(None, {gi: np.ascontiguousarray(x)})
        gt = cv2.resize(cv2.imread(os.path.join(a.veri, "maskeler", f), cv2.IMREAD_UNCHANGED), (mw, mh),
                        interpolation=cv2.INTER_NEAREST)
        r = np.full((H, W), np.nan, np.float32); bek = np.zeros((H, W), np.float32)
        if not yeni_parca:
            akis = dis.calc(gri, onceki[1], None)
            s = gri.shape[1] / W
            Fl = (cv2.resize(akis, (W, H), interpolation=cv2.INTER_AREA) / s).transpose(2, 0, 1).astype(np.float32)
            pz = Lg[0, 1] > Lg[0, 0]
            par = kestir(Fl, pz)
            if par is not None:
                r = cv2.medianBlur(geo.run(None, {"F": Fl[None], "P": par.reshape(1, 8, 1, 1)})[0][0, 0].astype(np.float32), 3)
                bek = (np.abs(np.tensordot(par, B[:8], 1)) + np.abs(np.tensordot(par, B[8:], 1))).astype(np.float32)
        onceki = (t, gri)
        np.savez(os.path.join(a.cikti, f"{n:04d}.npz"), F=Fz[0].astype(np.float16), L=Lg[0].astype(np.float32),
                 r=r, bek=bek, gt=gt, yeni=yeni_parca, ad=f)
        n += 1
    print(f"{n} kare yazıldı → {a.cikti}")


if __name__ == "__main__":
    sys.exit(main())
