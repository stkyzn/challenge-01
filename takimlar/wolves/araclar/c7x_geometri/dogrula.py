import os, sys, numpy as np, onnxruntime as rt
D = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, D); from ornek import ornek
art = sys.argv[1]; rng = np.random.default_rng(1)
ex = rt.InferenceSession(os.path.join(D, "geo.onnx"), providers=["TIDLExecutionProvider", "CPUExecutionProvider"],
        provider_options=[{"tidl_tools_path": os.environ["TIDL_TOOLS_PATH"], "artifacts_folder": art}, {}])
cp = rt.InferenceSession(os.path.join(D, "geo.onnx"), providers=["CPUExecutionProvider"])
for k in range(3):
    F, P = ornek(rng)
    a = cp.run(None, {"F": F, "P": P})[0]; b = ex.run(None, {"F": F, "P": P})[0]
    print(ex.get_providers()) if k == 0 else None; print(f"float ort {a.mean():.3f} | tidl ort {b.mean():.3f} | mutlak fark medyan {np.median(abs(a-b)):.3f} p95 {np.percentile(abs(a-b),95):.3f}")
