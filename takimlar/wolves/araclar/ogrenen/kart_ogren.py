#!/usr/bin/env python3
"""Çalışırken öğrenen model — kartta uçtan uca ölçüm (üç çekirdek birlikte).

Her kare, sırayla:
  1. C7x (TIDL): kroki_seg_ogren — orijinal karar + uyarlanan başlığın farkı (w, b GİRDİ) + 304 kanallı özellikler
  2. A53: önceki kareyle optik akış (OpenCV DIS; bu betikte DMPAC-DOF yerine — uygulamada DOF), düzlem akışı modeli
     ve artığı → sahte etiketli hücreler (zemin: artık küçük, engel: artık büyük; yeterli paralaks şartı)
  3. MCU R5F: örnekler RPMsg ile gider, R5F SGD adımı atar, yeni (w, b) gelir → BİR SONRAKİ karede C7x'e girdi
Ölçüm (önce-tahmin-sonra-öğren): her kare o ana kadar öğrenilmiş ağırlıkla tahmin edilir. Etiketler (maskeler/)
YALNIZ ölçüm içindir, öğrenmeye girmez.

    sudo su; source /opt/t3-edgeai-env
    sudo bash mcu/r5f_imu/r5f.sh yukle
    python3 araclar/ogrenen/kart_ogren.py test-seti --artifacts model/artifacts_ogren2 [--ogrenici py]
"""
import argparse, csv, os, sys, time
import numpy as np, cv2

D = os.path.dirname(os.path.abspath(__file__))
KOK = os.path.abspath(os.path.join(D, "..", ".."))
sys.path.insert(0, os.path.join(KOK, "src"))
from kroki.ogrenen import HG, WG, PyOgrenici, R5fOgrenici, nicemle, ornek_ozellik, sahte_etiket   # noqa: E402

H, W = HG, WG


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("veri", help="goruntuler/ + maskeler/ (+ kaynak.csv) klasörü, ör. test-seti")
    ap.add_argument("--onnx", default=os.path.join(KOK, "model", "kroki_seg_ogren.onnx"))
    ap.add_argument("--artifacts", default=os.path.join(KOK, "model", "artifacts_ogren2"))
    ap.add_argument("--cpu", action="store_true", help="TIDL yerine CPU (karşılaştırma)")
    ap.add_argument("--ogrenici", choices=["r5f", "py"], default="r5f")
    ap.add_argument("--oran", type=float, default=0.002)
    ap.add_argument("--bag", type=float, default=0.01)
    ap.add_argument("--sinir", type=float, default=0.5)
    ap.add_argument("--t-abs", type=float, default=0.6)
    ap.add_argument("--t-rel", type=float, default=0.35)
    ap.add_argument("--m-min", type=float, default=1.5)
    ap.add_argument("--max-dt", type=float, default=0.1)
    ap.add_argument("--kare", type=int, default=0, help="yalnız ilk N kare")
    a = ap.parse_args()

    import onnxruntime as rt
    so = rt.SessionOptions(); so.log_severity_level = 3
    if a.cpu:
        s = rt.InferenceSession(a.onnx, providers=["CPUExecutionProvider"], sess_options=so)
    else:
        s = rt.InferenceSession(a.onnx, providers=["TIDLExecutionProvider", "CPUExecutionProvider"],
                                provider_options=[{"tidl_tools_path": "null", "artifacts_folder": a.artifacts,
                                                   "core_number": 1}, {}], sess_options=so)
        if "TIDLExecutionProvider" not in s.get_providers():
            sys.exit("TIDLExecutionProvider açılamadı (root + source /opt/t3-edgeai-env)")
    gi = s.get_inputs()[0].name
    bas0 = np.load(os.path.join(D, "bas0.npy"))
    w0 = bas0[:304].astype(np.float64); b0 = float(bas0[304])
    og = R5fOgrenici(bas0, a.oran, a.bag, a.sinir) if a.ogrenici == "r5f" else PyOgrenici(bas0, a.oran, a.bag, a.sinir)
    wb = bas0.copy()
    rng = np.random.default_rng(0)
    dis = cv2.DISOpticalFlow_create(cv2.DISOPTICAL_FLOW_PRESET_MEDIUM)

    adlar = sorted(os.listdir(os.path.join(a.veri, "goruntuler")))
    zaman = {}
    kc = os.path.join(a.veri, "kaynak.csv")
    if os.path.exists(kc):
        zaman = {r["ad"]: float(r["tum_zaman_damgasi"]) for r in csv.DictReader(open(kc))}
    if a.kare:
        adlar = adlar[: a.kare]
    c_orj = np.zeros((2, 2), np.int64); c_og = np.zeros((2, 2), np.int64)
    sure = {"c7x": [], "akis": [], "etiket": [], "r5f": []}
    onceki = None; guncelleme = 0
    for k, ad in enumerate(adlar):
        bgr = cv2.imread(os.path.join(a.veri, "goruntuler", ad))
        gt = cv2.imread(os.path.join(a.veri, "maskeler", os.path.splitext(ad)[0] + ".png"), cv2.IMREAD_UNCHANGED)
        x = np.ascontiguousarray(bgr[:, :, ::-1].transpose(2, 0, 1)[None])
        t0 = time.perf_counter()
        orj, fark, F, L = s.run(None, {gi: x, "w": wb[:304].reshape(1, 304, 1, 1).astype(np.float32),
                                    "b": np.full((1, 1, 1, 1), wb[304], np.float32)})
        sure["c7x"].append(time.perf_counter() - t0)
        v = gt != 255
        tah = (cv2.resize(fark[0, 0], (gt.shape[1], gt.shape[0]), interpolation=cv2.INTER_LINEAR) > 0).astype(int)
        np.add.at(c_og, (gt[v].astype(int), tah[v]), 1)
        np.add.at(c_orj, (gt[v].astype(int), orj.reshape(gt.shape)[v].astype(int)), 1)

        gri = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        t = zaman.get(os.path.splitext(ad)[0], k / 15.0)
        if onceki is not None and t - onceki[0] <= a.max_dt:
            t1 = time.perf_counter()
            akis = dis.calc(gri, onceki[1], None)
            olc = gri.shape[1] / W
            Fl = (cv2.resize(akis, (W, H), interpolation=cv2.INTER_AREA) / olc).transpose(2, 0, 1)
            t2 = time.perf_counter()
            d0 = L[0, 1] - L[0, 0]                                 # orijinal başlık (sahte etiket seçimi için)
            et = sahte_etiket(Fl, d0, rng, a.t_abs, a.t_rel, a.m_min)
            t3 = time.perf_counter()
            sure["akis"].append(t2 - t1); sure["etiket"].append(t3 - t2)
            if et is not None:
                idx, y = et
                q, ol = nicemle(ornek_ozellik(F[0], idx))           # F: 2x2 havuzlu özellik
                wb = og.guncelle(q, ol, y)
                sure["r5f"].append(time.perf_counter() - t3)
                guncelleme += 1
        onceki = (t, gri)

    def miou(c):
        tp = np.diag(c); u = c.sum(0) + c.sum(1) - tp
        return float(np.mean(tp / np.maximum(u, 1)))

    def teh(c):
        return c[0, 1] / max(c[0].sum(), 1)
    ms = {k: (1e3 * np.mean(v) if v else 0.0, 1e3 * np.max(v) if v else 0.0) for k, v in sure.items()}
    print(f"kare {len(adlar)}, güncelleme {guncelleme} ({'MCU R5F' if a.ogrenici == 'r5f' else 'Python'}), "
          f"model {'CPU' if a.cpu else 'C7x/TIDL ' + os.path.basename(a.artifacts)}")
    print(f"mIoU orijinal {miou(c_orj):.4f} (tehlikeli {teh(c_orj):.2%}) → çalışırken öğrenen {miou(c_og):.4f} "
          f"(tehlikeli {teh(c_og):.2%})  Δ {miou(c_og) - miou(c_orj):+.4f}")
    print("süre ms (ort/en çok): " + ", ".join(f"{k} {m:.1f}/{x:.1f}" for k, (m, x) in ms.items()))
    if a.ogrenici == "r5f":
        print(f"R5F son güncelleme: SGD {og.son.get('sgd_us')} us, kayma {og.son.get('kayma', 0):.4f}")
        og.kapat()


if __name__ == "__main__":
    sys.exit(main())
