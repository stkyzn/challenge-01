#!/usr/bin/env python3
"""Kuş bakışı mesafe doğrulaması (D4'ün veri seti sürümü): IMU eğimi + kamera yüksekliği ile IPM'in verdiği
zemin uzaklığını, Kinect derinliğinden ölçülen gerçek uzaklıkla karşılaştırır.

Gerçek: otomatik etikette zemin (1) olan ve derinliği olan piksel → 3B nokta P (ROS iç parametreleri,
training/otomatik_etiket.py ile aynı) → yatay uzaklık |P - (P·g)g| (g: aynı karenin IMU aşağı vektörü).
Tahmin: aynı piksel → KusBakisi.zemine (yalnızca g ve h). Fark yalnızca IPM'in varsayımlarından gelir
(düz zemin, h sabit, IMU eğimi doğru).

    PYTHONPATH=src ~/Projects/kroki-venv/bin/python araclar/ipm_dogrula.py \
        ~/Projects/videolar/rgbd_dataset_freiburg2_pioneer_360 ~/Projects/veri/tum_zemin/rgbd_dataset_freiburg2_pioneer_360
"""
import argparse
import sys
from pathlib import Path

import cv2
import numpy as np

KOK = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(KOK / "src"))
from kroki.attitude import Tutum, yukle_R_cam_imu  # noqa: E402
from kroki.geometry import KusBakisi  # noqa: E402
from kroki.sources.imu import CsvImu  # noqa: E402

K_TUM = np.array([[525.0, 0, 319.5], [0, 525.0, 239.5], [0, 0, 1]])  # ROS varsayılanı (640x480)


def liste(p):
    r = [l.split() for l in Path(p).read_text().splitlines() if l.strip() and not l.startswith("#")]
    return np.array([float(x[0]) for x in r]), [x[1] for x in r]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("tum")
    ap.add_argument("etiket", help="otomatik_etiket.py çıktısı (maskeler/<damga>.png)")
    ap.add_argument("--h", type=float, default=0.60, help="kamera yüksekliği (m)")
    ap.add_argument("--kare", type=int, default=60)
    ap.add_argument("--tau", type=float, default=0.1, help="tutum alçak geçiren filtre zaman sabiti (sn)")
    ap.add_argument("--duzeltme-yaz", action="store_true",
                    help="ortalama IMU→zemin kayıklığını config/kroki.yaml → zemin_duzeltme olarak yaz (bu dizi kalibrasyon dizisi olur)")
    ap.add_argument("--duzeltmesiz", action="store_true", help="config'teki zemin_duzeltme'yi uygulama")
    ap.add_argument("--duzlem", action="store_true",
                    help="IMU yerine derinlikten oturtulan zemin düzlemini kullan (g ve h; IPM kodunun üst sınırı)")
    a = ap.parse_args()
    tum, et = Path(a.tum).expanduser(), Path(a.etiket).expanduser()
    imu = CsvImu(tum)
    R = yukle_R_cam_imu(KOK / "config" / "kroki.yaml", zemin_duzeltme=not (a.duzeltmesiz or a.duzeltme_yaz))
    kb = KusBakisi(K_TUM, a.h)
    dt, dn = liste(tum / "depth.txt")
    maskeler = sorted((et / "maskeler").glob("*.png"))
    sec = [maskeler[i] for i in np.linspace(0, len(maskeler) - 1, min(a.kare, len(maskeler))).astype(int)]
    v, u = np.mgrid[0:480, 0:640]
    tum_hata, tum_d, egimler, sapma, hler, gs, ns = [], [], [], [], [], [], []
    for m_yol in sec:
        damga = float(m_yol.stem)
        j = int(np.argmin(np.abs(dt - damga)))
        if abs(dt[j] - damga) > 0.02:
            continue
        m = cv2.imread(str(m_yol), cv2.IMREAD_UNCHANGED)
        d = cv2.imread(str(tum / dn[j]), cv2.IMREAD_UNCHANGED).astype(np.float64) / 5000.0
        sec_p = (m == 1) & (d > 0)
        if sec_p.sum() < 500:
            continue
        # IMU: filtreyi karenin 5·tau öncesinden 200 Hz ile çalıştır (ısınma)
        t = Tutum(R, tau=a.tau)
        for tt in np.arange(damga - 5 * a.tau, damga + 1e-9, 0.005):
            g = t.guncelle(imu.accel_at(tt), tt)
        uv = np.c_[u[sec_p], v[sec_p]].astype(np.float64)
        P = (np.linalg.inv(K_TUM) @ np.c_[uv, np.ones(len(uv))].T) * d[sec_p]
        imu_g = g
        # derinlikten düzlem: en küçük kareler (n·P = h), n kamera çerçevesinde aşağı
        c = P.mean(1)
        n = np.linalg.svd(P - c[:, None], full_matrices=False)[0][:, 2]
        n = n if n @ imu_g > 0 else -n
        aci = np.degrees(np.arccos(np.clip(n @ imu_g, -1, 1)))
        sapma.append(aci)
        gs.append(imu_g)
        ns.append(n)
        hler.append(float(n @ c))
        if a.duzlem:
            g = n
            kb.h = float(n @ c)
            t.g = n
        egimler.append(t.egim)
        yatay = P - np.outer(g, g @ P)
        gercek = np.linalg.norm(yatay, axis=0)
        tahmin = np.linalg.norm(kb.zemine(g, uv), axis=1)
        ok = np.isfinite(tahmin)
        tum_hata.append((tahmin[ok] - gercek[ok]) / gercek[ok])
        tum_d.append(gercek[ok])
    if not tum_hata:
        sys.exit("eşleşen kare yok")
    e, dd = np.concatenate(tum_hata), np.concatenate(tum_d)
    print(f"{len(tum_hata)} kare, {len(e)} zemin pikseli | IMU eğimi medyan {np.median(egimler):.1f}° "
          f"(aralık {min(egimler):.1f}…{max(egimler):.1f}°) | h = {kb.h if a.duzlem else a.h} m"
          f"{' (düzlemden)' if a.duzlem else ''}")
    print(f"IMU aşağı yönü ile derinlik düzlemi normali arasındaki açı: medyan {np.median(sapma):.2f}°, "
          f"p90 {np.percentile(sapma, 90):.2f}° | düzlemden h medyan {np.median(hler):.3f} m")
    gm, nm = np.mean(gs, 0), np.mean(ns, 0)
    gm, nm = gm / np.linalg.norm(gm), nm / np.linalg.norm(nm)
    print(f"ortalama kayıklık IMU→düzlem: {np.degrees(np.arccos(np.clip(gm @ nm, -1, 1))):.2f}°, "
          f"eksen (kamera çerçevesi) {np.round(np.cross(gm, nm) / max(np.linalg.norm(np.cross(gm, nm)), 1e-9), 3)}")
    if a.duzeltme_yaz:
        import datetime
        import yaml
        eksen = np.cross(gm, nm)
        aci = float(np.arcsin(np.linalg.norm(eksen)))
        Rd = cv2.Rodrigues(eksen / np.linalg.norm(eksen) * aci)[0]
        yol = KOK / "config" / "kroki.yaml"
        c = yaml.safe_load(yol.read_text())
        c["zemin_duzeltme"] = {
            "R": np.round(Rd, 6).tolist(),
            "aciklama": "a_kamera = R @ R_cam_imu @ a_imu. IMU aşağı yönünü Kinect derinliğinden oturtulan zemin düzlemi "
                        "normaline çeviren sabit dönüş (mocap dikeyi zemin normaliyle ~1° farklı).",
            "aci_deg": round(float(np.degrees(aci)), 3),
            "kaynak": f"araclar/ipm_dogrula.py --duzeltme-yaz {tum.name} ({len(gs)} kare, tau {a.tau})",
            "tarih": datetime.date.today().isoformat(),
        }
        bas = yol.read_text().splitlines()[0] + "\n"
        yol.write_text(bas + yaml.safe_dump(c, allow_unicode=True, sort_keys=False, width=120))
        print(f"yazıldı: {yol} → zemin_duzeltme ({np.degrees(aci):.2f}°)")
    print("uzaklık    piksel   bağıl hata medyan   |hata| medyan   |hata| p90")
    for lo in (0.5, 1, 2, 3, 4):
        k = (dd >= lo) & (dd < lo + (0.5 if lo == 0.5 else 1))
        if k.sum() < 100:
            continue
        print(f"{lo:>3}-{lo + (0.5 if lo == 0.5 else 1):<3} m  {k.sum():8d}   {np.median(e[k]) * 100:+7.1f} %"
              f"          {np.median(np.abs(e[k])) * 100:6.1f} %       {np.percentile(np.abs(e[k]), 90) * 100:6.1f} %")


if __name__ == "__main__":
    main()
