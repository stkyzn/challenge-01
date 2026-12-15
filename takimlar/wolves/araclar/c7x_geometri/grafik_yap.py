#!/usr/bin/env python3
# Düzlem akışı (8 parametreli, Longuet-Higgins): akış = sum_k a_k * B_k(x,y); x,y normalize ([-1,1] civarı)
# u = a0 + a1 x + a2 y + a6 x^2 + a7 xy ; v = a3 + a4 x + a5 y + a6 xy + a7 y^2   (piksel cinsinden, a'lar ARM'de IMU+odometriden)
import numpy as np, onnx
from onnx import helper as h, TensorProto as T, numpy_helper as nh
H, W = 72, 128
y, x = np.mgrid[0:H, 0:W].astype(np.float32); x = (x - W / 2) / (W / 2); y = (y - H / 2) / (W / 2)
z, o = np.zeros_like(x), np.ones_like(x)
Bu = np.stack([o, x, y, z, z, z, x * x, x * y]); Bv = np.stack([z, z, z, o, x, y, x * y, y * y])
B = np.concatenate([Bu, Bv])[None]          # 1x16xHxW sabit desen
inits = [nh.from_array(B.astype(np.float32), "B"),
         nh.from_array(np.concatenate([np.eye(8), np.eye(8)], 0).reshape(16, 8, 1, 1).astype(np.float32), "kopya"),
         nh.from_array(np.kron(np.eye(2), np.ones((1, 8))).reshape(2, 16, 1, 1).astype(np.float32), "topla8"),
         nh.from_array(-np.ones((1, 1, 1, 1), np.float32), "eksi"),
         nh.from_array(np.ones((1, 2, 1, 1), np.float32), "topla2")]
nodes = [h.make_node("Conv", ["P", "kopya"], ["P16"]),                # 1x8x1x1 -> 1x16x1x1
         h.make_node("Mul", ["P16", "B"], ["terim"]),                 # yayımla: 1x16xHxW
         h.make_node("Conv", ["terim", "topla8"], ["tahmin"]),        # 1x2xHxW beklenen zemin akışı
         h.make_node("Mul", ["tahmin", "eksi"], ["ntahmin"]),
         h.make_node("Add", ["F", "ntahmin"], ["fark"]),
         h.make_node("Abs", ["fark"], ["mut"]),
         h.make_node("Conv", ["mut", "topla2"], ["artik"])]            # |du|+|dv| (L1 artık)
g = h.make_graph(nodes, "geo2", [h.make_tensor_value_info("F", T.FLOAT, [1, 2, H, W]), h.make_tensor_value_info("P", T.FLOAT, [1, 8, 1, 1])],
                 [h.make_tensor_value_info("artik", T.FLOAT, [1, 1, H, W])], inits)
m = onnx.shape_inference.infer_shapes(h.make_model(g, opset_imports=[h.make_opsetid("", 11)]))
onnx.checker.check_model(m); import os; d = os.path.dirname(os.path.abspath(__file__)); onnx.save(m, os.path.join(d, "geo.onnx")); np.save(os.path.join(d, "B.npy"), B); print("yazildi")
