#!/usr/bin/env python3
"""Kamera–IMU kalibrasyonu (2 serbestlik derecesi): ivme yönünü kamera optik çerçevesindeki
dünya-aşağı yönüne çeviren EN KÜÇÜK sabit dönüş R_cam_imu (yerçekimi ekseni etrafındaki 3. bileşen = 0).

Referans: groundtruth.txt (mocap). Dünya z dikey ve yukarı: hareket düzlemsel (z aralığı ~0,06 m),
kamera yüksekliği +0,56 m, görüntü dik (zemin altta). Kamera optik çerçevesi: x sağ, y görüntüde aşağı, z ileri.

Kullanım: python3 araclar/kamera_imu_kalib.py <tum_dizini> <config/kroki.yaml>
"""
import sys
from datetime import date
from pathlib import Path

import numpy as np
import yaml

PENCERE = 0.5      # sn, ivme alçak geçiren (ortalama) penceresi
TOL_NORM = 0.3     # m/s², | |a| - g_medyan | sınırı (durağana yakın)
TOL_GT_ACC = 0.3   # m/s², gt'den türetilen kamera ivmesi sınırı


def load(p):
    return np.loadtxt(p, comments="#")


def quat_to_R(q):  # qx qy qz qw -> R (kamera -> dünya)
    x, y, z, w = q.T
    return np.stack([
        np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1),
        np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1),
        np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1)], -2)


def win_mean(ts, v, tq, w):
    cs = np.vstack([np.zeros((1, v.shape[1])), np.cumsum(v, 0)])
    lo, hi = np.searchsorted(ts, tq - w / 2), np.searchsorted(ts, tq + w / 2)
    n = np.maximum(hi - lo, 1)
    return (cs[hi] - cs[lo]) / n[:, None], hi - lo


def unit(v):
    return v / np.linalg.norm(v, axis=-1, keepdims=True)


def min_rot(a, b):
    """a'yı b'ye çeviren en küçük dönüş (Rodrigues); ekseni a×b, a ve b etrafında bileşeni yok."""
    a, b = unit(a), unit(b)
    v, c = np.cross(a, b), float(np.dot(a, b))
    s = np.linalg.norm(v)
    if s < 1e-12:
        return np.eye(3)
    k = v / s
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    ang = np.arctan2(s, c)
    return np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * K @ K


def angdeg(u, v):
    return np.degrees(np.arccos(np.clip(np.sum(unit(u) * unit(v), -1), -1, 1)))


def prep(d, tau=0.0):
    acc, gt = load(d / "accelerometer.txt"), load(d / "groundtruth.txt")
    gt = gt[np.unique(gt[:, 0], return_index=True)[1]]  # yinelenen damgalar (türevde 0'a bölme)
    ta, a = acc[:, 0] + tau, acc[:, 1:4]
    tg, pos, q = gt[:, 0], gt[:, 1:4], gt[:, 4:8]
    down_c = np.einsum("nji,j->ni", quat_to_R(q), np.array([0, 0, -1.0]))  # R^T (0,0,-1)
    # gt kamera ivmesi (konumdan, 0,5 s yumuşatılmış ikinci türev)
    ps, _ = win_mean(tg, pos, tg, PENCERE)
    vel = np.gradient(ps, tg, axis=0)
    vs, _ = win_mean(tg, vel, tg, PENCERE)
    gacc = np.linalg.norm(np.gradient(vs, tg, axis=0), axis=1)
    m = (tg > ta[0] + PENCERE) & (tg < ta[-1] - PENCERE)
    tg, down_c, gacc, pos = tg[m], down_c[m], gacc[m], pos[m]
    al, n = win_mean(ta, a, tg, PENCERE)
    g_med = np.median(np.linalg.norm(a, axis=1))
    ok = (n > 0) & (np.abs(np.linalg.norm(al, axis=1) - g_med) < TOL_NORM) & (gacc < TOL_GT_ACC)
    return dict(t=tg[ok], a=al[ok], down=down_c[ok], n_all=int(m.sum()), g_med=float(g_med),
                z_range=float(np.ptp(gt[:, 3])), z_mean=float(gt[:, 3].mean()))


def main():
    d, out = Path(sys.argv[1]), Path(sys.argv[2])
    P = prep(d)
    a, dn = P["a"], P["down"]
    R = min_rot(unit(a).mean(0), unit(dn).mean(0))
    before, after = angdeg(a, dn), angdeg(a @ R.T, dn)
    half = len(a) // 2
    R1 = min_rot(unit(a[:half]).mean(0), unit(dn[:half]).mean(0))
    R2 = min_rot(unit(a[half:]).mean(0), unit(dn[half:]).mean(0))
    rot_ang = lambda M: float(np.degrees(np.arccos(np.clip((np.trace(M) - 1) / 2, -1, 1))))
    # saat ofseti taraması (eğim değişimi küçük: düz çıkması beklenir)
    taus = np.arange(-0.5, 0.501, 0.05)
    scan = []
    for tau in taus:
        Q = prep(d, tau)
        Rt = min_rot(unit(Q["a"]).mean(0), unit(Q["down"]).mean(0))
        scan.append(float(np.median(angdeg(Q["a"] @ Rt.T, Q["down"]))))
    # eğim bileşenleri (kamera x ve z eksenleri etrafında), görüntüde aşağı (+y) eksenine göre
    def tilts(v):
        v = unit(v).mean(0)
        return float(np.degrees(np.arctan2(v[2], v[1]))), float(np.degrees(np.arctan2(v[0], v[1])))
    rp = dict(ivme_ham=tilts(a), ivme_duzeltilmis=tilts(a @ R.T), gt=tilts(dn))
    axis = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    axis = unit(axis) if np.linalg.norm(axis) > 0 else axis

    rapor = {
        "ornek": f"{len(a)} / {P['n_all']} gt anı (durağana yakın filtre sonrası)",
        "g_medyan": round(P["g_med"], 4),
        "gt_z_araligi_m": round(P["z_range"], 4), "gt_z_ort_m": round(P["z_mean"], 4),
        "aci_once_medyan_p95": [round(float(np.median(before)), 2), round(float(np.percentile(before, 95)), 2)],
        "aci_sonra_medyan_p95": [round(float(np.median(after)), 2), round(float(np.percentile(after, 95)), 2)],
        "donus_acisi_deg": round(rot_ang(R), 3), "donus_ekseni_kamera": [round(float(x), 4) for x in axis],
        "yari1_yari2_fark_deg": round(rot_ang(R1.T @ R2), 3),
        "egim_zy_xy_deg": {k: [round(x, 2) for x in v] for k, v in rp.items()},
        "saat_ofseti_tarama": {f"{t:+.2f}": round(s, 3) for t, s in zip(taus, scan)},
    }
    for k, v in rapor.items():
        print(f"{k}: {v}")

    doc = {"imu_kalibrasyon": {
        "R_cam_imu": [[round(float(x), 6) for x in row] for row in R],
        "aciklama": "a_kamera = R_cam_imu @ a_imu (ham accelerometer.txt ekseni -> kamera optik çerçevesi: "
                    "x sağ, y görüntüde aşağı, z ileri). Dönüş sonrası durgun ivme dünya-aşağı yönünü gösterir.",
        "serbestlik_derecesi": 2,
        "sinir": "Yerçekimi ekseni etrafındaki 3. bileşen 0 kabul edildi (pioneer_360'ta eğim <1° değiştiği için "
                 "gözlenemez). Eğimin büyük değiştiği sahnelerde ek hata olabilir; bkz. docs/olcumler.md.",
        "kaynak": "TUM fr2/pioneer_360: accelerometer.txt + groundtruth.txt; araclar/kamera_imu_kalib.py",
        "donus_acisi_deg": rapor["donus_acisi_deg"],
        "kalan_aci_medyan_deg": rapor["aci_sonra_medyan_p95"][0],
        "kalan_aci_p95_deg": rapor["aci_sonra_medyan_p95"][1],
        "tarih": date.today().isoformat(),
    }}
    out.parent.mkdir(parents=True, exist_ok=True)
    rest = {}
    if out.exists():
        rest = yaml.safe_load(out.read_text()) or {}
        rest.pop("imu_kalibrasyon", None)
    head = "# KROKİ yapılandırması. imu_kalibrasyon bölümü araclar/kamera_imu_kalib.py ile üretilir; elle düzenlemeyin.\n"
    out.write_text(head + yaml.safe_dump({**rest, **doc}, allow_unicode=True, sort_keys=False, width=110))
    print(f"yazıldı: {out}")


if __name__ == "__main__":
    main()
