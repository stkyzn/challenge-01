#!/usr/bin/env python3
"""Zemin odometrisini TUM hareket yakalama (groundtruth.txt) yörüngesiyle karşılaştırır.

Kareler TUM rgb/ klasöründen gerçek damgalarıyla okunur, kartla aynı geometriye (512x288, kırpmasız) küçültülür.
Maske: model/kroki_seg.onnx (CPU). Eğim: CsvImu + Tutum (config/kroki.yaml).
Gerçek: kameranın dünya xy konumu ve ileri ekseninin yatay açısı (yaw).
Ölçüt: ATE (2B katı hizalama sonrası konum hatası RMSE), toplam yol, yol başına sürüklenme, yaw hatası.

    PYTHONPATH=src ~/Projects/egitim-venv/bin/python araclar/odometri_dogrula.py \
        ~/Projects/videolar/rgbd_dataset_freiburg2_pioneer_slam2 --cizim ~/Projects/videolar/odometri_slam2.png
"""
import argparse
import math
import sys
from pathlib import Path

import cv2
import numpy as np

KOK = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(KOK / "src"))
from kroki.attitude import Tutum, yukle_R_cam_imu  # noqa: E402
from kroki.geometry import KusBakisi, K_olcekle  # noqa: E402
from kroki.odometry import ZeminOdometri, katı_2b  # noqa: E402
from tum import CsvImu, K_TUM  # noqa: E402



def quat_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("tum")
    ap.add_argument("--onnx", default=str(KOK / "model" / "kroki_seg.onnx"))
    ap.add_argument("--h", type=float, default=0.60)
    ap.add_argument("--adim", type=int, default=1, help="her N. kare (kare hızını düşürme denemesi)")
    ap.add_argument("--sinir", type=int, default=0, help="ilk N kare (0 = hepsi)")
    ap.add_argument("--cizim", default="")
    ap.add_argument("--poz-csv", default="",
                    help="model çalıştırmadan, kroki.app --poz-kayit CSV'sini değerlendir (ör. kartta DOF'lu odometri)")
    ap.add_argument("--jiro", type=float, default=None, metavar="KAYMA",
                    help="BENZETİM: dönüşü jiroskoptan al; jiroskop = mocap yaw farkı + KAYMA °/sn sabit kayma + gürültü "
                         "(TUM'da jiroskop yok; kart IMU'sunda durgun kayma ~0,05 °/sn ölçüldü)")
    ap.add_argument("--jiro-gurultu", type=float, default=0.02, help="adım başına yaw gürültüsü std (°)")
    ap.add_argument("--jiro-isaret", type=float, default=1.0)
    a = ap.parse_args()
    d = Path(a.tum).expanduser()
    if a.poz_csv:
        P = np.loadtxt(Path(a.poz_csv).expanduser(), delimiter=",", skiprows=1, ndmin=2)
        frame_t = np.array([float(l.split()[0]) for l in (d / "rgb.txt").read_text().splitlines()
                            if l.strip() and not l.startswith("#")])
        rel = frame_t - frame_t[0]
        i = np.clip(np.searchsorted(rel, P[:, 0]), 1, len(rel) - 1)
        i = np.where(np.abs(rel[i - 1] - P[:, 0]) < np.abs(rel[i] - P[:, 0]), i - 1, i)   # medya zamanı → TUM karesi
        degerlendir(d, frame_t[i], P[:, 1:4], len(P), None, a.cizim)
        return

    import onnxruntime as ort
    sess = ort.InferenceSession(a.onnx, providers=["CPUExecutionProvider"])
    gi = sess.get_inputs()[0].name
    H, W = sess.get_inputs()[0].shape[2:]
    imu = CsvImu(d)
    tutum = Tutum(yukle_R_cam_imu(KOK / "config" / "kroki.yaml"))
    kb = KusBakisi(K_olcekle(K_TUM, (640, 480), (W, H)), a.h)
    odo = ZeminOdometri(kb)

    rows = [l.split() for l in (d / "rgb.txt").read_text().splitlines() if l.strip() and not l.startswith("#")]
    rows = rows[::a.adim][: a.sinir or None]
    tahmin, damga = [], []
    t_son = None
    if a.jiro is not None:
        gt = np.loadtxt(d / "groundtruth.txt", comments="#")
        gyaw_gt = np.unwrap([math.atan2(*(quat_R(q[[4, 5, 6, 7]])[:, 2][[1, 0]])) for q in gt])
        ts_all = np.array([float(r[0]) for r in rows])
        jiro_yaw = a.jiro_isaret * np.interp(ts_all, gt[:, 0], gyaw_gt) + math.radians(a.jiro) * (ts_all - ts_all[0])
        jiro_yaw += np.cumsum(np.random.default_rng(0).normal(0, math.radians(a.jiro_gurultu), len(ts_all)))
    for k, (ts, yol) in enumerate(rows):
        ts = float(ts)
        for tt in (np.arange(t_son + 0.005, ts + 1e-9, 0.005) if t_son else np.arange(ts - 3, ts + 1e-9, 0.005)):
            tutum.guncelle(imu.accel_at(tt), tt)
        t_son = ts
        bgr = cv2.resize(cv2.imread(str(d / yol)), (W, H), interpolation=cv2.INTER_AREA)
        m = sess.run(None, {gi: np.ascontiguousarray(bgr[:, :, ::-1].transpose(2, 0, 1)[None])})[0].reshape(H, W)
        dyaw = None if a.jiro is None or k == 0 else float(jiro_yaw[k] - jiro_yaw[k - 1])
        p = odo.guncelle(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), m, tutum.g, ts, dyaw=dyaw)
        tahmin.append(p)
        damga.append(ts)
    degerlendir(d, np.array(damga), np.array(tahmin), len(rows), odo.reddedilen, a.cizim)


def degerlendir(d, damga, tahmin, n_kare, reddedilen, cizim):
    gt = np.loadtxt(d / "groundtruth.txt", comments="#")
    # gerçek: damgaya en yakın mocap pozu (|dt| < 20 ms)
    j = np.clip(np.searchsorted(gt[:, 0], damga), 1, len(gt) - 1)
    j = np.where(np.abs(gt[j - 1, 0] - damga) < np.abs(gt[j, 0] - damga), j - 1, j)
    ok = np.abs(gt[j, 0] - damga) < 0.02
    G = gt[j[ok]]
    gxy = G[:, 1:3]
    gyaw = np.array([math.atan2(*(quat_R(q[[4, 5, 6, 7]])[:, 2][[1, 0]])) for q in G])
    T = tahmin[ok]
    # 2B katı hizalama (ölçek YOK: ölçek bizim tahminimiz, düzeltilmez)
    th, t, _ = katı_2b(gxy, T[:, :2], esik=1e9, tekrar=1)
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    hiz = T[:, :2] @ R.T + t
    e = np.linalg.norm(hiz - gxy, axis=1)
    yol_g = np.linalg.norm(np.diff(gxy, axis=0), axis=1).sum()
    yol_t = np.linalg.norm(np.diff(T[:, :2], axis=0), axis=1).sum()
    dyaw = np.angle(np.exp(1j * (np.unwrap(T[:, 2]) + th - np.unwrap(gyaw))))
    dyaw -= dyaw[0]
    toplam_don = np.abs(np.diff(np.unwrap(gyaw))).sum()
    print(f"{d.name}: {n_kare} kare ({n_kare / (damga[-1] - damga[0]):.1f} Hz), {ok.sum()} gerçekle eşleşti"
          + (f", reddedilen adım {reddedilen}" if reddedilen is not None else ""))
    print(f"gerçek yol {yol_g:.2f} m, tahmin {yol_t:.2f} m (ölçek oranı {yol_t / yol_g:.3f}); "
          f"toplam dönüş {math.degrees(toplam_don):.0f}°")
    print(f"ATE (konum hatası) RMSE {math.sqrt((e ** 2).mean()):.3f} m, medyan {np.median(e):.3f} m, "
          f"son {e[-1]:.3f} m  → yol başına %{math.sqrt((e ** 2).mean()) / yol_g * 100:.1f}")
    print(f"yaw hatası: son {math.degrees(dyaw[-1]):+.1f}°, en büyük |{math.degrees(np.abs(dyaw).max()):.1f}|°")
    if cizim:
        o = 60
        allp = np.vstack([gxy, hiz])
        lo, hi = allp.min(0) - 0.3, allp.max(0) + 0.3
        s = 700 / (hi - lo).max()
        img = np.full((int((hi - lo)[1] * s) + 2 * o, int((hi - lo)[0] * s) + 2 * o, 3), 255, np.uint8)

        def px(p):
            return np.c_[(p[:, 0] - lo[0]) * s + o, img.shape[0] - ((p[:, 1] - lo[1]) * s + o)].astype(np.int32)
        cv2.polylines(img, [px(gxy)], False, (0, 150, 0), 2, cv2.LINE_AA)
        cv2.polylines(img, [px(hiz)], False, (0, 0, 220), 2, cv2.LINE_AA)
        cv2.putText(img, "yesil: gercek (mocap)   kirmizi: zemin odometrisi", (10, 25), cv2.FONT_HERSHEY_SIMPLEX,
                    0.6, (0, 0, 0), 1, cv2.LINE_AA)
        cv2.putText(img, f"{d.name}  ATE {math.sqrt((e ** 2).mean()):.2f} m / yol {yol_g:.1f} m", (10, 50),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 1, cv2.LINE_AA)
        cv2.line(img, (o, img.shape[0] - 20), (o + int(s), img.shape[0] - 20), (0, 0, 0), 2)
        cv2.putText(img, "1 m", (o, img.shape[0] - 26), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
        cv2.imwrite(str(Path(cizim).expanduser()), img)


if __name__ == "__main__":
    main()
