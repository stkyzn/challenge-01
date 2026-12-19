#!/usr/bin/env python3
"""kroki_seg_ogren.onnx'i (çalışma anında ağırlık alan başlık) TIDL'e derler ve PC öykünmesiyle doğrular.

Seçenekler training/tidl_derle.py ile aynı (edgeai-tidl-tools 11_00_06_00, tensor_bits 8, accuracy_level 1,
quantization_scale_type 4, add_data_convert_ops 3). Ek: uyarlanan başlığın katmanları 16 bit
(advanced_options:output_feature_16bit_names_list, docs/tidl_fsg_quantization.md C.1); w ve b girdileri kalibrasyonda
w0 çevresinde rastgele seçilir, böylece nicemleme aralığı öğrenme sırasındaki kaymayı kapsar.
Kalibrasyon kareleri yalnız EĞİTİM bölümlerinden.

    export TIDL_TOOLS_PATH=~/Projects/tidl_tools_11_00_06_00/tidl_tools
    ~/Projects/tidl-venv/bin/python tidl_derle_ogren.py              # derle + ayrı süreçte doğrula
    ~/Projects/tidl-venv/bin/python tidl_derle_ogren.py --sadece-dogrula
"""
import argparse, os, re, shutil, subprocess, sys, time
from pathlib import Path
import numpy as np

D = Path(__file__).resolve().parent
KOK = D.parents[1]
sys.path.insert(0, str(KOK / "training"))
from tidl_derle import gunluge, kareler, secim, oku   # noqa: E402

BAS16 = "ogren_Fw, ogren_top, fark"


def agirlik(rng, w0, olcek):
    """w0 çevresinde bir ağırlık: eleman başına göreli gürültü + ortak ölçek; b0 ± 2."""
    w = w0[:-1] * rng.uniform(1 - olcek, 1 + olcek) + rng.normal(0, olcek * np.abs(w0[:-1]).mean(), len(w0) - 1)
    b = w0[-1] + rng.uniform(-2, 2)
    return w.reshape(1, -1, 1, 1).astype(np.float32), np.full((1, 1, 1, 1), b, np.float32)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--onnx", default=str(KOK / "model" / "kroki_seg_ogren.onnx"))
    ap.add_argument("--artifacts", default=str(KOK / "model" / "artifacts_ogren"))
    ap.add_argument("--veri", default="~/Projects/veri/kroki_seg")
    ap.add_argument("--kalib-kare", type=int, default=50)
    ap.add_argument("--kalib-tekrar", type=int, default=10)
    ap.add_argument("--olcek", type=float, default=0.5, help="kalibrasyonda w'nin w0'dan göreli sapması")
    ap.add_argument("--dogrula", type=int, default=20)
    ap.add_argument("--bas16", type=int, default=1, help="uyarlanan başlık katmanları 16 bit (1) ya da 8 bit (0)")
    ap.add_argument("--sadece-dogrula", action="store_true")
    a = ap.parse_args()

    tools = os.environ.get("TIDL_TOOLS_PATH")
    if not tools or not Path(tools, "tidl_model_import_onnx.so").exists():
        sys.exit("TIDL_TOOLS_PATH ayarlı değil (…/tidl_tools_11_00_06_00/tidl_tools)")
    if tools not in os.environ.get("LD_LIBRARY_PATH", "").split(":"):
        os.environ["LD_LIBRARY_PATH"] = tools + ":" + os.environ.get("LD_LIBRARY_PATH", "")
        os.execv(sys.executable, [sys.executable] + sys.argv)
    import onnxruntime as rt

    art = Path(a.artifacts).expanduser(); veri = Path(a.veri).expanduser()
    gunluk = art.parent / "derleme_gunlugu_ogren.txt"
    w0 = np.load(D / "bas0.npy")
    so = rt.SessionOptions(); so.log_severity_level = 3
    if a.sadece_dogrula:
        return dogrula(rt, so, a.onnx, tools, art, veri, gunluk, a.dogrula, w0)

    if art.exists():
        shutil.rmtree(art)
    art.mkdir(parents=True)
    opts = {"tidl_tools_path": tools, "artifacts_folder": str(art), "tensor_bits": 8, "debug_level": 0,
            "max_num_subgraphs": 16, "accuracy_level": 1,
            "advanced_options:calibration_frames": a.kalib_kare, "advanced_options:calibration_iterations": a.kalib_tekrar,
            "advanced_options:quantization_scale_type": 4, "advanced_options:add_data_convert_ops": 3,
            }
    if a.bas16:
        opts["advanced_options:output_feature_16bit_names_list"] = BAS16
    print("derleme seçenekleri:", opts, flush=True)
    gunluk.unlink(missing_ok=True)
    kal = kareler(veri, ["egitim", "egitim_nyu"], a.kalib_kare)
    rng = np.random.default_rng(0)
    t0 = time.time()
    with gunluge(gunluk):
        s = rt.InferenceSession(a.onnx, providers=["TIDLCompilationProvider", "CPUExecutionProvider"],
                                provider_options=[opts, {}], sess_options=so)
        for i, (_, x) in enumerate(kal):
            w, b = agirlik(rng, w0, a.olcek if i else 0.0)       # ilk kare tam w0
            s.run(None, {"inputNet_IN": x, "w": w, "b": b})
        del s
    print(f"derleme bitti: {(time.time() - t0) / 60:.1f} dk -> {art}", flush=True)
    log = re.sub(r"\x1b\[[0-9;]*m", "", gunluk.read_text(errors="replace"))
    oz = re.search(r"\| C7x\s*\|\s*(\d+)\s*\|\s*(\d+)\s*\|\s*\n\| CPU\s*\|\s*(\d+)", log)
    print("katman dağılımı:", f"C7x {oz.group(1)} düğüm ({oz.group(2)} alt-grafik), CPU {oz.group(3)}" if oz else "özet yok", flush=True)
    for l in log.splitlines():
        if re.search(r"not supported|unsupported|ERROR|Error", l) and "VX_ZONE_ERROR" not in l:
            print("  günlük:", l.strip()[:200], flush=True)
    if a.dogrula:
        sys.exit(subprocess.run([sys.executable, __file__, "--sadece-dogrula", "--onnx", a.onnx, "--artifacts", str(art),
                                 "--veri", str(veri), "--dogrula", str(a.dogrula)]).returncode)


def dogrula(rt, so, onnx_yol, tools, art, veri, gunluk, n, w0):
    """Öykünme (C7x ile bit uyumlu) ile float ONNX: fark farkı ve karar uyumu; w0'da ve kaymış w'de."""
    with gunluge(gunluk):
        ex = rt.InferenceSession(onnx_yol, providers=["TIDLExecutionProvider", "CPUExecutionProvider"],
                                 provider_options=[{"tidl_tools_path": tools, "artifacts_folder": str(art)}, {}], sess_options=so)
    cpu = rt.InferenceSession(onnx_yol, providers=["CPUExecutionProvider"])
    rng = np.random.default_rng(1)
    for b_ad in ["dogrulama", "dogrulama_nyu"]:
        for olcek in (0.0, 0.3):
            fark_hata, uyum, orj_uyum = [], [], []
            for s_ad in secim(veri / b_ad, n):
                x = oku(veri / b_ad, s_ad)
                w, b = agirlik(rng, w0, olcek)
                girdi = {"inputNet_IN": x, "w": w, "b": b}
                with gunluge(gunluk):
                    o_t, f_t = ex.run(None, girdi)[:2]
                o_c, f_c = cpu.run(None, girdi)[:2]
                fark_hata.append(np.abs(f_t - f_c).mean()); uyum.append(((f_t > 0) == (f_c > 0)).mean())
                orj_uyum.append((o_t == o_c).mean())
            print(f"{b_ad} w-sapma {olcek}: |fark TIDL - float| ort {np.mean(fark_hata):.3f}, karar uyumu %{100 * np.mean(uyum):.2f} "
                  f"| orijinal çıktı uyumu %{100 * np.mean(orj_uyum):.2f}", flush=True)


if __name__ == "__main__":
    main()
