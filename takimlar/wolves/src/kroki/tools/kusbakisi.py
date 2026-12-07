"""Çevrimdışı kuş bakışı denemesi (PC): TUM videosu + accelerometer.txt → zemin modeli → IPM grid.

Çıktı: yan yana video (solda kamera + maske + ayak izi noktaları, sağda kuş bakışı grid) ve terminal özeti.
Kartta canlı sürüm app.py'de olacak; bu araç geometri/IMU zincirini görsel olarak sınamak için.

    cd takimlar/wolves
    PYTHONPATH=src ~/Projects/egitim-venv/bin/python -m kroki.tools.kusbakisi \
        --video ~/Projects/videolar/pioneer_360.mp4 --tum ~/Projects/videolar/rgbd_dataset_freiburg2_pioneer_360 \
        --cikis ~/Projects/videolar/pioneer_360_kusbakisi.mp4
"""
import argparse
from pathlib import Path

import cv2
import numpy as np

from kroki.attitude import Tutum, yukle_R_cam_imu
from kroki.geometry import KusBakisi, K_olcekle, ciz
from kroki.sources.imu import CsvImu

KOK = Path(__file__).resolve().parents[3]
K_TUM = np.array([[525.0, 0, 319.5], [0, 525.0, 239.5], [0, 0, 1]])  # ROS varsayılanı, 640x480
RENK = np.array([[40, 40, 230], [40, 200, 40]], np.uint8)  # BGR: engel kırmızı, zemin yeşil


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--video", required=True)
    ap.add_argument("--tum", required=True, help="accelerometer.txt + rgb.txt içeren TUM dizini")
    ap.add_argument("--onnx", default=str(KOK / "model" / "kroki_seg.onnx"))
    ap.add_argument("--h", type=float, default=0.60, help="kamera yüksekliği (m)")
    ap.add_argument("--cikis", default="")
    ap.add_argument("--adim", type=int, default=1, help="her N. kare")
    a = ap.parse_args()

    import onnxruntime as ort
    sess = ort.InferenceSession(a.onnx, providers=["CPUExecutionProvider"])
    giris = sess.get_inputs()[0].name
    H, W = sess.get_inputs()[0].shape[2:]
    imu = CsvImu(Path(a.tum).expanduser())
    tutum = Tutum(yukle_R_cam_imu(KOK / "config" / "kroki.yaml"))
    kb = KusBakisi(K_olcekle(K_TUM, (640, 480), (W, H)), a.h)
    cap = cv2.VideoCapture(str(Path(a.video).expanduser()))
    yaz, i, t_son = None, -1, None
    egim = []
    while True:
        ok, bgr = cap.read()
        if not ok:
            break
        i += 1
        pts = cap.get(cv2.CAP_PROP_POS_MSEC) / 1000.0
        s = imu.for_media_time(pts)
        # filtreyi önceki kareden bu kareye kadar 200 Hz ile besle
        for tt in (np.arange(t_son + 0.005, s.t + 1e-9, 0.005) if t_son is not None else np.arange(s.t - 3, s.t + 1e-9, 0.005)):
            tutum.guncelle(imu.accel_at(tt), tt)
        t_son = s.t
        egim.append((tutum.egim, tutum.yuvarlanma))
        if i % a.adim:
            continue
        bgr = cv2.resize(bgr, (W, H), interpolation=cv2.INTER_AREA)
        x = np.ascontiguousarray(bgr[:, :, ::-1].transpose(2, 0, 1)[None])
        m = sess.run(None, {giris: x})[0].reshape(H, W)
        grid = kb.izdusum(m, tutum.g)
        sol = cv2.addWeighted(bgr, 0.55, RENK[np.minimum(m, 1)], 0.45, 0)
        for u, v in kb.ayak_izi(m).astype(int):
            cv2.circle(sol, (int(u), min(int(v), H - 1)), 1, (0, 255, 255), -1)
        cv2.putText(sol, f"egim {tutum.egim:+.1f}  yuvarlanma {tutum.yuvarlanma:+.1f} derece", (6, 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
        sag = ciz(grid, olcek=3)
        h2 = max(sol.shape[0], sag.shape[0])
        pano = np.zeros((h2, sol.shape[1] + sag.shape[1], 3), np.uint8)
        pano[:sol.shape[0], :sol.shape[1]] = sol
        pano[:sag.shape[0], sol.shape[1]:] = sag
        if a.cikis:
            if yaz is None:
                yaz = cv2.VideoWriter(str(Path(a.cikis).expanduser()), cv2.VideoWriter_fourcc(*"mp4v"), 15,
                                      (pano.shape[1], pano.shape[0]))
                cv2.imwrite(str(Path(a.cikis).expanduser().with_suffix(".jpg")), pano)
            yaz.write(pano)
    if yaz is not None:
        yaz.release()
    e = np.array(egim)
    print(f"{i + 1} kare | eğim medyan {np.median(e[:, 0]):+.1f}° (p5 {np.percentile(e[:, 0], 5):+.1f}, "
          f"p95 {np.percentile(e[:, 0], 95):+.1f}) | yuvarlanma medyan {np.median(e[:, 1]):+.1f}°")


if __name__ == "__main__":
    main()
