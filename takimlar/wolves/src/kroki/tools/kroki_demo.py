"""Uçtan uca çevrimdışı KROKİ demosu (PC): TUM dizisi → zemin modeli → IMU eğimi → kuş bakışı →
odometri → kroki hafızası → A* → video.

Pano: sol üst kamera + maske, sol alt anlık kuş bakışı; sağda büyüyen kroki (robot, iz, A* yolu, hedef).
Hedef: --hedef baslangic (girişe güvenli dönüş; varsayılan) ya da kesif (önde ±30° en uzak boş hücre).
Poz: --poz odo (zemin odometrisi; varsayılan) ya da gt (TUM mocap; odometri yerine yedek, README'de belirtilmeli).

    cd takimlar/wolves
    PYTHONPATH=src ~/Projects/egitim-venv/bin/python -m kroki.tools.kroki_demo \
        ~/Projects/videolar/rgbd_dataset_freiburg2_pioneer_slam --cikis ~/Projects/videolar/kroki_slam.mp4
"""
import argparse
import math
import time
from pathlib import Path

import cv2
import numpy as np

from kroki.attitude import Tutum, yukle_R_cam_imu
from kroki.geometry import KusBakisi, K_olcekle, ciz
from kroki.occupancy import Kroki
from kroki.odometry import ZeminOdometri
from kroki.planner import Planlayici, yon_onerisi
from kroki.sources.imu import CsvImu

KOK = Path(__file__).resolve().parents[3]
K_TUM = np.array([[525.0, 0, 319.5], [0, 525.0, 239.5], [0, 0, 1]])
RENK = np.array([[40, 40, 230], [40, 200, 40]], np.uint8)  # BGR


def quat_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def gt_pozlari(d, damgalar):
    """TUM mocap → ilk kareye göre düzlemsel poz (x ileri, y sol, yaw)."""
    gt = np.loadtxt(d / "groundtruth.txt", comments="#")
    j = np.clip(np.searchsorted(gt[:, 0], damgalar), 0, len(gt) - 1)
    out = []
    for g in gt[j]:
        f = quat_R(g[4:8])[:, 2]
        out.append((g[1], g[2], math.atan2(f[1], f[0])))
    out = np.array(out)
    x0, y0, a0 = out[0]
    c, s = math.cos(-a0), math.sin(-a0)
    dx, dy = out[:, 0] - x0, out[:, 1] - y0
    return np.c_[c * dx - s * dy, s * dx + c * dy, np.unwrap(out[:, 2]) - a0]


def kroki_ciz(kr, sinif, yasak, iz, poz, yol, hedef, boyut=576, gorus_m=10.0):
    """Robot merkezli gorus_m × gorus_m pencere."""
    n = int(round(gorus_m / kr.s))
    r, c, _ = kr.dunyadan(np.array([poz[:2]]))
    r0, c0 = int(r[0]) - n // 2, int(c[0]) - n // 2
    img = np.full((n, n, 3), 128, np.uint8)
    rr0, cc0 = max(r0, 0), max(c0, 0)
    rr1, cc1 = min(r0 + n, kr.n), min(c0 + n, kr.n)
    parca = np.full((rr1 - rr0, cc1 - cc0, 3), 128, np.uint8)
    sn, ys = sinif[rr0:rr1, cc0:cc1], yasak[rr0:rr1, cc0:cc1]
    parca[sn == 0] = (255, 255, 255)
    parca[(sn != 1) & ys] = (190, 190, 255)              # robot yarıçapı kadar şişirilmiş bölge
    parca[sn == 1] = (0, 0, 0)
    img[rr0 - r0:rr1 - r0, cc0 - c0:cc1 - c0] = parca
    k = boyut / n
    img = cv2.resize(img, (boyut, boyut), interpolation=cv2.INTER_NEAREST)

    def px(rc):
        rc = np.asarray(rc, np.float64).reshape(-1, 2)
        return np.c_[(rc[:, 1] - c0 + 0.5) * k, (rc[:, 0] - r0 + 0.5) * k].astype(np.int32)

    if len(iz) > 1:
        ri, ci, _ = kr.dunyadan(np.array(iz)[:, :2])
        cv2.polylines(img, [px(np.c_[ri, ci])], False, (200, 120, 0), 2, cv2.LINE_AA)
    if yol:
        cv2.polylines(img, [px(yol)], False, (0, 170, 0), 3, cv2.LINE_AA)
    if hedef is not None:
        cv2.drawMarker(img, tuple(px([hedef])[0]), (0, 120, 255), cv2.MARKER_STAR, 22, 2)
    p = px(np.c_[r, c])[0]
    uc = (int(p[0] + 18 * math.cos(poz[2])), int(p[1] - 18 * math.sin(poz[2])))
    cv2.arrowedLine(img, tuple(p), uc, (255, 0, 255), 3, cv2.LINE_AA, tipLength=0.4)
    cv2.line(img, (10, boyut - 12), (10 + int(1 / kr.s * k), boyut - 12), (0, 0, 0), 2)
    cv2.putText(img, "1 m", (10, boyut - 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1, cv2.LINE_AA)
    return img


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("tum")
    ap.add_argument("--onnx", default=str(KOK / "model" / "kroki_seg.onnx"))
    ap.add_argument("--h", type=float, default=0.60)
    ap.add_argument("--poz", choices=("odo", "gt"), default="odo")
    ap.add_argument("--hedef", choices=("baslangic", "kesif"), default="baslangic")
    ap.add_argument("--bilinmeyen", choices=("pahali", "yasak"), default="pahali")
    ap.add_argument("--planla-her", type=int, default=10, help="her N karede bir A*")
    ap.add_argument("--sinir", type=int, default=0)
    ap.add_argument("--cikis", default="")
    a = ap.parse_args()
    d = Path(a.tum).expanduser()

    import onnxruntime as ort
    sess = ort.InferenceSession(a.onnx, providers=["CPUExecutionProvider"])
    gi = sess.get_inputs()[0].name
    H, W = sess.get_inputs()[0].shape[2:]
    imu = CsvImu(d)
    tutum = Tutum(yukle_R_cam_imu(KOK / "config" / "kroki.yaml"))
    kb = KusBakisi(K_olcekle(K_TUM, (640, 480), (W, H)), a.h)
    odo = ZeminOdometri(kb)
    kr = Kroki()
    pl = Planlayici(bilinmeyen=a.bilinmeyen)

    rows = [l.split() for l in (d / "rgb.txt").read_text().splitlines() if l.strip() and not l.startswith("#")]
    rows = rows[: a.sinir or None]
    damgalar = np.array([float(r[0]) for r in rows])
    gtp = gt_pozlari(d, damgalar) if a.poz == "gt" else None
    yaz, iz, yol, hedef, oneri = None, [], None, None, ""
    sure = {"model": [], "kroki": [], "astar": []}
    t_son = None
    for k, (ts, dosya) in enumerate(rows):
        ts = float(ts)
        for tt in (np.arange(t_son + 0.005, ts + 1e-9, 0.005) if t_son else np.arange(ts - 3, ts + 1e-9, 0.005)):
            tutum.guncelle(imu.accel_at(tt), tt)
        t_son = ts
        bgr = cv2.resize(cv2.imread(str(d / dosya)), (W, H), interpolation=cv2.INTER_AREA)
        t0 = time.perf_counter()
        m = sess.run(None, {gi: np.ascontiguousarray(bgr[:, :, ::-1].transpose(2, 0, 1)[None])})[0].reshape(H, W)
        t1 = time.perf_counter()
        poz = odo.guncelle(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), m, tutum.g, ts) if gtp is None else gtp[k]
        yerel = kb.izdusum(m, tutum.g)
        kr.isle(yerel, kb, poz)
        iz.append(poz)
        t2 = time.perf_counter()
        sure["model"].append(t1 - t0)
        sure["kroki"].append(t2 - t1)
        sinif = kr.siniflar()
        r, c, _ = kr.dunyadan(np.array([poz[:2]]))
        bas = (int(r[0]), int(c[0]))
        if k % a.planla_her == 0 and k > 30:
            t3 = time.perf_counter()
            if a.hedef == "baslangic":
                r0, c0, _ = kr.dunyadan(np.zeros((1, 2)))
                hedef = (int(r0[0]), int(c0[0]))
            else:
                hedef = pl.kesif_hedefi(sinif, bas, poz[2])
            yol = pl.planla(sinif, bas, hedef) if hedef is not None else None
            oneri = yon_onerisi(yol, poz[2], kr.s)[0] if yol else "yol bulunamadi"
            sure["astar"].append(time.perf_counter() - t3)
        if not a.cikis:
            continue
        _, yasak, _ = pl.maliyet(sinif)
        sag = kroki_ciz(kr, sinif, yasak, iz, poz, yol, hedef)
        kam = cv2.addWeighted(bgr, 0.55, RENK[np.minimum(m, 1)], 0.45, 0)
        cv2.putText(kam, f"egim {tutum.egim:+.1f} derece", (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (255, 255, 255), 1, cv2.LINE_AA)
        yb = ciz(yerel, olcek=3)
        yb = cv2.resize(yb, (int(yb.shape[1] * 288 / yb.shape[0]), 288), interpolation=cv2.INTER_NEAREST)
        alt = np.full((288, 512, 3), 40, np.uint8)
        alt[:, (512 - yb.shape[1]) // 2:(512 - yb.shape[1]) // 2 + yb.shape[1]] = yb
        sol = np.vstack([kam, alt])
        pano = np.hstack([sol, sag])
        hedef_ad = "giris (baslangic)" if a.hedef == "baslangic" else "kesif"
        for i, t in enumerate([f"KROKI  poz: {'zemin odometrisi' if gtp is None else 'mocap (yedek)'}  hedef: {hedef_ad}",
                               f"oneri: {oneri}"]):
            cv2.putText(pano, t, (520, 22 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(pano, t, (520, 22 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
        if yaz is None:
            yaz = cv2.VideoWriter(str(Path(a.cikis).expanduser()), cv2.VideoWriter_fourcc(*"mp4v"), 20,
                                  (pano.shape[1], pano.shape[0]))
        yaz.write(pano)
    if yaz is not None:
        yaz.release()
        cv2.imwrite(str(Path(a.cikis).expanduser().with_suffix(".jpg")), pano)
    ms = {k: 1000 * np.mean(v) if v else 0 for k, v in sure.items()}
    print(f"{len(rows)} kare | PC süreleri (ort): model {ms['model']:.1f} ms (CPU), odometri+kroki {ms['kroki']:.1f} ms, "
          f"A* {ms['astar']:.1f} ms ({len(sure['astar'])} kez) | son öneri: {oneri}")


if __name__ == "__main__":
    main()
