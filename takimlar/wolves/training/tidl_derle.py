#!/usr/bin/env python3
"""kroki_seg.onnx'i PC'de TIDL'e (AM67A, edgeai-tidl-tools 11_00_06_00 — kart C7x yazılımıyla uyumlu) derler; isteğe bağlı PC öykünmesiyle doğrular.

Seçenekler edgeai-tidl-tools 11_00_08_00 examples/osrt_python (common_utils.py, ort/onnxrt_ep.py, README.md):
- tensor_bits 8, accuracy_level 1 (ileri bias kalibrasyonu), calibration_frames/iterations (README: en az 10),
- advanced_options:quantization_scale_type 4 (asimetrik, kanal başına; docs/tidl_fsg_quantization.md önerisi),
- advanced_options:add_data_convert_ops 3 (uint8 girdi/çıktı dönüşümü DSP'de),
- advanced_options:c7x_firmware_version "11_00_00_00" (kart SDK 11.00 yamasız C7x yazılımı; 11_00_08_00
  derlemesi yamalı yazılım için ayrı değer ister — docs/version_compatibility_table.md).
Kalibrasyon kareleri yalnızca EĞİTİM bölümlerinden (--kalib-bolum, varsayılan egitim + egitim_nyu), eşit paylı ve eşit aralıklı seçilir.
Doğrulama: --dogrula-bolum (varsayılan dogrulama + dogrulama_nyu), her biri ayrı raporlanır.

Ortam: ~/Projects/tidl-venv (onnxruntime_tidl 1.15.0 x86; execstack bayrağı araclar/execstack_temizle.py ile temizlendi)
    TIDL_TOOLS_PATH=~/Projects/tidl_tools_11_00_06_00/tidl_tools ~/Projects/tidl-venv/bin/python training/tidl_derle.py
Çıktı: model/artifacts/ (+ model/derleme_gunlugu.txt)
"""
import argparse
import contextlib
import csv
import os
import re
import shutil
import sys
import time
from pathlib import Path

import cv2
import numpy as np

KOK = Path(__file__).resolve().parents[1]


@contextlib.contextmanager
def gunluge(yol):
    """C/C++ kütüphanesinin stdout/stderr çıktısını (TIDL derleyici günlüğü) dosyaya yönlendirir."""
    sys.stdout.flush()
    sys.stderr.flush()
    f = open(yol, "ab")
    eski = os.dup(1), os.dup(2)
    os.dup2(f.fileno(), 1)
    os.dup2(f.fileno(), 2)
    try:
        yield
    finally:
        sys.stdout.flush()
        sys.stderr.flush()
        os.dup2(eski[0], 1)
        os.dup2(eski[1], 2)
        f.close()


def secim(bolum_dir, n):
    names = [r["dosya"] for r in csv.DictReader(open(bolum_dir / "liste.csv"))]
    return [names[i] for i in np.linspace(0, len(names) - 1, n).astype(int)]


def oku(bolum_dir, s):
    return cv2.imread(str(bolum_dir / "goruntuler" / s))[:, :, ::-1].transpose(2, 0, 1)[None].copy()


def kareler(veri, bolumler, n):
    """n kareyi bölümlere eşit paylaştırır (artan ilk bölümlere)."""
    pay = [n // len(bolumler) + (i < n % len(bolumler)) for i in range(len(bolumler))]
    return [(s, oku(veri / b, s)) for b, k in zip(bolumler, pay) for s in secim(veri / b, k)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--onnx", default=str(KOK / "model" / "kroki_seg.onnx"))
    ap.add_argument("--artifacts", default=str(KOK / "model" / "artifacts"))
    ap.add_argument("--veri", default="~/Projects/veri/kroki_seg")
    ap.add_argument("--kalib-kare", type=int, default=50)
    ap.add_argument("--kalib-bolum", nargs="+", default=["egitim", "egitim_nyu"])
    ap.add_argument("--dogrula-bolum", nargs="+", default=["dogrulama", "dogrulama_nyu"])
    ap.add_argument("--kalib-tekrar", type=int, default=10, help="README: en az 10; kare×tekrar kadar tek çekirdekte ~6 sn öykünme")
    ap.add_argument("--c7x-firmware", default="", help="yalnızca 11_00_08_00 araçlarında: 11_00_00_00")
    ap.add_argument("--dogrula", type=int, default=40, help="derleme sonrası PC öykünmesiyle N doğrulama karesi (0=yok)")
    ap.add_argument("--sadece-dogrula", action="store_true", help="derlemeden, var olan artifacts ile doğrula")
    a = ap.parse_args()

    tools = os.environ.get("TIDL_TOOLS_PATH")
    if not tools or not Path(tools, "tidl_model_import_onnx.so").exists():
        sys.exit("TIDL_TOOLS_PATH ayarlı değil ya da yanlış (…/tidl_tools_11_00_06_00/tidl_tools)")
    if tools not in os.environ.get("LD_LIBRARY_PATH", "").split(":"):  # dlopen yolu süreç başında okunur
        os.environ["LD_LIBRARY_PATH"] = tools + ":" + os.environ.get("LD_LIBRARY_PATH", "")
        os.execv(sys.executable, [sys.executable] + sys.argv)
    import onnx
    import onnxruntime as rt

    art = Path(a.artifacts).expanduser()
    veri = Path(a.veri).expanduser()
    onnx_yol = str(Path(a.onnx).expanduser())
    gunluk = art.parent / "derleme_gunlugu.txt"
    so = rt.SessionOptions()
    so.log_severity_level = 3
    if a.sadece_dogrula:
        return dogrula(rt, so, onnx_yol, tools, art, veri, gunluk, a.dogrula, a.dogrula_bolum)
    if art.exists():
        shutil.rmtree(art)
    art.mkdir(parents=True)
    opts = {
        "tidl_tools_path": tools,
        "artifacts_folder": str(art),
        "tensor_bits": 8,
        "debug_level": 0,
        "max_num_subgraphs": 16,
        "accuracy_level": 1,
        "advanced_options:calibration_frames": a.kalib_kare,
        "advanced_options:calibration_iterations": a.kalib_tekrar,
        "advanced_options:quantization_scale_type": 4,
        "advanced_options:add_data_convert_ops": 3,
    }
    if a.c7x_firmware:  # 11_00_08_00 araçları için; 11_00_06_00'da boş bırakılır
        opts["advanced_options:c7x_firmware_version"] = a.c7x_firmware
    print("derleme seçenekleri:", opts, flush=True)
    onnx.shape_inference.infer_shapes_path(onnx_yol, onnx_yol)
    gunluk.unlink(missing_ok=True)
    kal = kareler(veri, a.kalib_bolum, a.kalib_kare)
    print(f"derleniyor ({len(kal)} kalibrasyon karesi, {a.kalib_tekrar} tekrar); ayrıntı: {gunluk}", flush=True)
    t0 = time.time()
    with gunluge(gunluk):
        sess = rt.InferenceSession(onnx_yol, providers=["TIDLCompilationProvider", "CPUExecutionProvider"],
                                   provider_options=[opts, {}], sess_options=so)
        giris = sess.get_inputs()[0].name
        for _, x in kal:
            sess.run(None, {giris: x})
        del sess  # artifacts oturum kapanınca yazılır
    print(f"derleme bitti: {(time.time() - t0) / 60:.1f} dk -> {art}", flush=True)

    # Hızlandırıcı / CPU dağılımı: TIDL'in kendi "Subgraph Information Summary" tablosu
    log = re.sub(r"\x1b\[[0-9;]*m", "", gunluk.read_text(errors="replace"))
    ozet = re.search(r"\| C7x\s*\|\s*(\d+)\s*\|\s*(\d+)\s*\|\s*\n\| CPU\s*\|\s*(\d+)", log)
    if ozet:
        c7x, n_sub, n_cpu = map(int, ozet.groups())
        print(f"katman dağılımı: C7x/MMA {c7x} düğüm ({n_sub} alt-grafik), CPU {n_cpu} düğüm", flush=True)
    else:
        print("UYARI: derleme günlüğünde özet tablosu bulunamadı", flush=True)
    for l in log.splitlines():
        if re.search(r"not supported|unsupported|ERROR|Error", l) and "VX_ZONE_ERROR" not in l:
            print("  günlük:", l.strip()[:200], flush=True)
    if not (art / "subgraph_0_tidl_net.bin").exists():
        sys.exit("HATA: subgraph_0_tidl_net.bin üretilmedi; günlüğe bakın")

    if a.dogrula > 0:  # derleme ve çıkarım aynı süreçte olmaz (TI örnekleri de ayrı süreç kullanıyor)
        import subprocess
        r = subprocess.run([sys.executable, __file__, "--sadece-dogrula", "--onnx", onnx_yol, "--artifacts", str(art),
                            "--veri", str(veri), "--dogrula", str(a.dogrula), "--dogrula-bolum", *a.dogrula_bolum])
        sys.exit(r.returncode)


def dogrula(rt, so, onnx_yol, tools, art, veri, gunluk, n, bolumler):
    """PC öykünmesi (C7x/MMA ile bit-uyumlu): nicemlenmiş modelin doğruluğunu float ONNX ile karşılaştırır."""
    if True:
        with gunluge(gunluk):
            ex = rt.InferenceSession(onnx_yol, providers=["TIDLExecutionProvider", "CPUExecutionProvider"],
                                     provider_options=[{"tidl_tools_path": tools, "artifacts_folder": str(art)}, {}],
                                     sess_options=so)
        if "TIDLExecutionProvider" not in ex.get_providers():
            sys.exit("HATA: TIDLExecutionProvider açılamadı (öykünme CPU'ya düştü); günlüğe bakın")
        cpu_s = rt.InferenceSession(onnx_yol, providers=["CPUExecutionProvider"])
        giris = ex.get_inputs()[0].name
        for b in bolumler:
            sec = secim(veri / b, n)
            conf = {"float": np.zeros((2, 2), np.int64), "tidl": np.zeros((2, 2), np.int64)}
            for s in sec:
                x = oku(veri / b, s)
                gt = cv2.imread(str(veri / b / "maskeler" / s), cv2.IMREAD_UNCHANGED)
                v = gt != 255
                for k, se in (("float", cpu_s), ("tidl", ex)):
                    with gunluge(gunluk):
                        p = se.run(None, {giris: x})[0].reshape(gt.shape)
                    np.add.at(conf[k], (gt[v].astype(int), p[v].astype(int)), 1)
            for k, c in conf.items():
                tp = np.diag(c).astype(float)
                iou = tp / np.maximum(c.sum(0) + c.sum(1) - tp, 1)
                print(f"{b} ({len(sec)} kare) {k:5s}: mIoU {iou.mean() * 100:.2f}%  "
                      f"[engel {iou[0] * 100:.1f}%, zemin {iou[1] * 100:.1f}%]", flush=True)


if __name__ == "__main__":
    main()
