#!/usr/bin/env python3
"""Çalışırken öğrenen model — C7x tarafı: kroki_seg.onnx'e çalışma anında ağırlık alan bir başlık ekler.

Eğitilmiş başlık (304 → 2 sınıf, 1x1 Conv) sabit ağırlıklıdır; TIDL'de Conv ağırlığı çalışma anında değişemez. Bu
yüzden uyarlanan başlık, ağırlıkları GİRDİ olarak alan işlemlerle yazılır (C7x'te geo.onnx ile kanıtlanan desen):

    fark = Conv_birler( F ⊙ w ) + b        F: 1x304x72x128 özellik, w: 1x304x1x1, b: 1x1x1x1 (MCU R5F'ten)

fark > 0 → zemin. w = w0 = W[zemin] - W[engel], b = b0 iken orijinal modelle aynı karar. Çıktılar:
  zeminTIDL_cast_out : orijinal model kararı (uint8 288x512; karşılaştırma için)
  fark               : uyarlanan başlığın logit farkı (1x1x72x128)
  Fh                 : özellikler, 2x2 havuzlu (1x304x36x64; sahte etiketli hücrelerin örnekleri R5F'e gider)
  <LG> (4. çıktı)    : orijinal başlığın logitleri (1x2x72x128; sahte etiket seçimi)
Jüri değerlendirmesi bu modeli kullanmaz (model/kroki_seg.onnx ve model/artifacts değişmez).

    ~/Projects/egitim-venv/bin/python grafik_yap.py   → model/kroki_seg_ogren.onnx, araclar/ogrenen/bas0.npy
"""
import os
import numpy as np, onnx
from onnx import helper as h, TensorProto as T, numpy_helper as nh

D = os.path.dirname(os.path.abspath(__file__))
KOK = os.path.abspath(os.path.join(D, "..", ".."))
OZ = "/m/decoders.0/pred/pred.0/pred.0.0/Conv_output_0"
C, H, W = 304, 72, 128

m = onnx.load(os.path.join(KOK, "model", "kroki_seg.onnx"))
g = m.graph
ini = {i.name: nh.to_array(i) for i in g.initializer}
Wh = ini["m.decoders.0.pred.1.0.weight"][:, :, 0, 0]; bh = ini["m.decoders.0.pred.1.0.bias"]
w0 = (Wh[1] - Wh[0]).astype(np.float32); b0 = np.float32(bh[1] - bh[0])
np.save(os.path.join(D, "bas0.npy"), np.concatenate([w0, [b0]]).astype(np.float32))

g.initializer.append(nh.from_array(np.ones((1, C, 1, 1), np.float32), "ogren_birler"))
g.initializer.append(nh.from_array(np.ones((1, 1, H, W), np.float32), "ogren_harita"))
g.input.extend([h.make_tensor_value_info("w", T.FLOAT, [1, C, 1, 1]), h.make_tensor_value_info("b", T.FLOAT, [1, 1, 1, 1])])
g.node.extend([h.make_node("Mul", [OZ, "w"], ["ogren_Fw"], name="ogren_mul"),
               h.make_node("Conv", ["ogren_Fw", "ogren_birler"], ["ogren_top"], name="ogren_topla", kernel_shape=[1, 1]),
               # b (1x1x1x1 girdi) önce sabit haritayla çarpılıp 1x1xHxW yapılır (geo.onnx deseni: girdi x sabit yayımı);
               # doğrudan yayımlı Add, TIDL kalibrasyonunda çöküyordu
               h.make_node("Mul", ["b", "ogren_harita"], ["ogren_bh"], name="ogren_bmul"),
               h.make_node("Add", ["ogren_top", "ogren_bh"], ["fark"], name="ogren_b")])
# özellikler 2x2 ortalama havuzla küçültülüp çıkar (304x36x64, 2,8 MB): tam boy (11 MB) her karede A53'e taşınınca
# uygulama 29 → 16 FPS düşüyordu. Başlık doğrusal: w·havuz(F) = havuz(w·F), havuzlu örnekle öğrenmek tutarlı.
# Orijinal başlığın logitleri (2x72x128) de çıkar: sahte etiket seçimi bunlarla (d0) yapılır.
LG = "/m/decoders.0/pred/pred.1/pred.1.0/Conv_output_0"
g.node.append(h.make_node("AveragePool", [OZ], ["Fh"], name="ogren_havuz", kernel_shape=[2, 2], strides=[2, 2]))
g.output.extend([h.make_tensor_value_info("fark", T.FLOAT, [1, 1, H, W]), h.make_tensor_value_info("Fh", T.FLOAT, [1, C, H // 2, W // 2]),
                 h.make_tensor_value_info(LG, T.FLOAT, [1, 2, H, W])])
m = onnx.shape_inference.infer_shapes(m)
onnx.checker.check_model(m)
yol = os.path.join(KOK, "model", "kroki_seg_ogren.onnx")
onnx.save(m, yol)

# doğrulama (CPU): w0/b0 ile fark > 0 orijinal karar (Resize öncesi logit farkı) ile aynı olmalı
import onnxruntime as rt
s = rt.InferenceSession(yol, providers=["CPUExecutionProvider"])
x = np.random.default_rng(0).integers(0, 255, (1, 3, 288, 512), dtype=np.uint8)
o, fark, Fh, L = s.run(None, {"inputNet_IN": x, "w": w0.reshape(1, C, 1, 1), "b": np.full((1, 1, 1, 1), b0, np.float32)})
ref = L[0, 1] - L[0, 0]
F = Fh
print("yazildi:", yol, "| fark - (w0·F+b0) en büyük:", float(np.abs(fark[0, 0] - ref).max()), "| çıktılar", o.shape, fark.shape, F.shape)
