#!/usr/bin/env python3
"""Eğitilmiş zemin modelini (train_seg.py → en_iyi.pth) ONNX'e aktarır.

- Model değerlendirme modunda: çıktı [1,1,288,512] sınıf haritası (0 engel, 1 zemin; argmax modelin içinde).
- opset 11, sabit boyut 1x3x288x512 (TI edgeai-tensorvision write_onnx_model ile aynı: opset 11, shape inference).
- Normalizasyon modele gömülür (TI osrt-model-tools tidlOnnxModelOptimize, mean 128 / scale 1/64):
  çıktı ONNX'in girdisi ham RGB piksel (uint8, NCHW, 0–255); ArgMax son katman olduğu için çıktı da uint8.
  Kartta ek ön-işlem gerekmez.
- PyTorch ile ONNX (onnxruntime CPU) çıktısı karşılaştırılır.
- --engel-payi b: zemin kararı için "zemin − engel puanı > b" şartı. Son 1x1 evrişime yalnızca engel kanalına +b
  sabit terim (bias) eklenir; ardından gelen bilineer büyütme sabiti korur → argmax'ta tam olarak eşik b.
  Grafik yapısı değişmez (Conv'a bias girdisi), TIDL'de ek katman yok. 14 Ara: fr1_floor'da b = 0,5 ile
  tehlikeli hata (engel→zemin) eski modelle aynı, kaçan zemin yarıya indi (docs/olcumler.md).

Ortam: ~/Projects/egitim-venv
    ~/Projects/egitim-venv/bin/python training/export_onnx.py ~/Projects/veri/egitim/<kosu>/en_iyi.pth
Çıktı: model/kroki_seg.onnx (varsayılan)
"""
import argparse
import csv
import sys
import warnings
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from train_seg import MEAN, SCALE, ti_model  # noqa: E402

H, W = 288, 512


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("ckpt")
    ap.add_argument("--cikis", default=str(Path(__file__).resolve().parents[1] / "model" / "kroki_seg.onnx"))
    ap.add_argument("--ti", default="~/Projects/edgeai-tensorlab-r11.0")
    ap.add_argument("--tidl-tools", default="~/Projects/edgeai-tidl-tools", help="osrt-model-tools için")
    ap.add_argument("--veri", default="~/Projects/veri/kroki_seg")
    ap.add_argument("--engel-payi", type=float, default=0.0, help="zemin kararı için puan farkı eşiği (0 = argmax)")
    a = ap.parse_args()
    warnings.filterwarnings("ignore")

    import onnx
    import onnxruntime as ort
    import torch

    model = ti_model(a.ti, None)
    ck = torch.load(Path(a.ckpt).expanduser(), map_location="cpu", weights_only=False)
    model.load_state_dict(ck["model"])
    model.eval()
    if a.engel_payi:
        son = model.decoders[0].pred[1][0]
        assert isinstance(son, torch.nn.Conv2d) and son.out_channels == 2 and son.bias is None, son
        yeni = torch.nn.Conv2d(son.in_channels, 2, son.kernel_size, son.stride, son.padding, bias=True)
        with torch.no_grad():
            yeni.weight.copy_(son.weight)
            yeni.bias.copy_(torch.tensor([a.engel_payi, 0.0]))    # kanal 0 engel, 1 zemin
        model.decoders[0].pred[1][0] = yeni
        print(f"engel payı: {a.engel_payi} (son evrişime engel kanalı sabiti)")
    print(f"yüklendi: {a.ckpt} (tur {ck.get('tur', -1) + 1}, mIoU {ck.get('miou', float('nan')) * 100:.1f}%)")

    class Sar(torch.nn.Module):  # TI modeli girdiyi liste olarak alır, tek tensör çıktısı ver
        def __init__(self, m):
            super().__init__()
            self.m = m

        def forward(self, x):
            o = self.m([x])
            return o[0] if isinstance(o, (list, tuple)) else o

    out = Path(a.cikis).expanduser()
    out.parent.mkdir(parents=True, exist_ok=True)
    ham = out.with_name(out.stem + "_normsuz.onnx")
    sar = Sar(model).eval()  # yeni modül eğitim modunda doğar; export sonrası o moda geri döndürülür
    x = torch.zeros(1, 3, H, W)
    torch.onnx.export(sar, x, str(ham), export_params=True, do_constant_folding=True, opset_version=11,
                      input_names=["input"], output_names=["zemin"])
    onnx.shape_inference.infer_shapes_path(str(ham), str(ham))

    # normalizasyonu modele göm (TI aracı)
    # paket __init__'i ağır bağımlılık (onnx_graphsurgeon) çekiyor: yalnızca bu dosyayı yükle (onnx + numpy)
    import importlib.util
    f = (Path(a.tidl_tools).expanduser() / "osrt-model-tools/osrt_model_tools/onnx_tools/tidl_onnx_model_utils"
         / "onnx_model_opt.py")
    spec = importlib.util.spec_from_file_location("onnx_model_opt", f)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    tidlOnnxModelOptimize = mod.tidlOnnxModelOptimize
    tidlOnnxModelOptimize(str(ham), str(out), scaleList=[SCALE] * 3, meanList=[MEAN] * 3)
    onnx.checker.check_model(onnx.load(str(out)))

    # doğrulama: birkaç gerçek karede PyTorch ve ONNX (ham piksel girdisi) aynı haritayı veriyor mu
    veri = Path(a.veri).expanduser() / "dogrulama"
    names = [r["dosya"] for r in csv.DictReader(open(veri / "liste.csv"))][::60]
    sess = ort.InferenceSession(str(out), providers=["CPUExecutionProvider"])
    giris, cikis = sess.get_inputs()[0], sess.get_outputs()[0]
    print(f"ONNX girdi {giris.name} {giris.shape} {giris.type} | çıktı {cikis.name} {cikis.shape} {cikis.type}")
    for n in names:
        rgb = cv2.imread(str(veri / "goruntuler" / n))[:, :, ::-1].astype(np.float32)
        t = torch.from_numpy(((rgb - MEAN) * SCALE).transpose(2, 0, 1)[None].copy())
        with torch.no_grad():
            p = sar(t).numpy().reshape(H, W)
        o = sess.run(None, {giris.name: rgb.astype(np.uint8).transpose(2, 0, 1)[None].copy()})[0].reshape(H, W)
        print(f"  {n}: piksel uyumu {np.mean(p == o) * 100:.3f}%")
    ham.unlink()
    print(f"yazıldı: {out} ({out.stat().st_size / 1e6:.1f} MB)")


if __name__ == "__main__":
    main()
