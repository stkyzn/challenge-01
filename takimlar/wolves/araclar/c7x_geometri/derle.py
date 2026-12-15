import os, sys, numpy as np, onnxruntime as rt
D = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, D); from ornek import ornek
art = sys.argv[1]; bits = int(sys.argv[2]); os.makedirs(art, exist_ok=True)
rng = np.random.default_rng(0)
opts = {"tidl_tools_path": os.environ["TIDL_TOOLS_PATH"], "artifacts_folder": art, "tensor_bits": bits, "debug_level": 0,
        "max_num_subgraphs": 16, "accuracy_level": 1,
        "advanced_options:calibration_frames": 20, "advanced_options:calibration_iterations": 3,
        "advanced_options:quantization_scale_type": 4, "advanced_options:add_data_convert_ops": 3}
so = rt.SessionOptions(); so.log_severity_level = 3
s = rt.InferenceSession(os.path.join(D, "geo.onnx"), providers=["TIDLCompilationProvider", "CPUExecutionProvider"], provider_options=[opts, {}], sess_options=so)
for _ in range(20):
    F, P = ornek(rng); s.run(None, {"F": F, "P": P})
del s
print("derleme bitti")
