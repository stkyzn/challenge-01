#!/usr/bin/env python3
"""TUM RGB-D (Pioneer) dizilerinden derinlik + RANSAC ile otomatik zemin maskesi.

Maske değerleri (docs/KROKI_TALIMATLAR.md bölüm 4): 1 = zemin, 0 = engel, 255 = yok sayılır.

Adımlar (kare başına):
  1. RGB karesine en yakın derinlik karesi (|dt| <= 20 ms; TUM associate.py varsayılanı).
  2. Derinlik / 5000 -> metre (TUM: fr2 ölçeği zaten uygulanmış). Geri izdüşüm ROS varsayılan iç
     parametreleriyle (525, 525, 319.5, 239.5): TUM, kayıtlı derinlik için bunu öneriyor.
  3. RANSAC: normali dünya-aşağı yönüne (groundtruth.txt; yoksa kamera +y) yakın, kameranın altında
     0,3–1,0 m'de en çok noktayı taşıyan düzlem; sonra en küçük karelerle inceltme.
  4. Etiket: |düzleme uzaklık| < eşik(z) -> 1; üstünde -> 0; altında / derinlik yok -> 255.
     Uzak (> max_derinlik) pikseller: düzlemin 0,3 m + eşik(z) üstündeyse 0 (duvar), değilse 255.
  5. Yakın-zemin doldurma: derinliği olmayan pikselin ışını düzlemi Kinect'in en yakın ölçüm
     mesafesinden daha yakında kesiyorsa ve o sütunda üstündeki en yakın N etiketli piksel zeminse -> 1.
  6. Zemin/engel sınırında bant -> 255.
İki geçiş: önce tüm karelerde düzlem bulunur, kamera yüksekliğinin medyanından sapanlar atlanır.

Çıktı (repo DIŞINA; training/README.md: eğitim verisi bu klasöre konmaz):
  <cikis>/<dizi>/maskeler/<rgb_damgası>.png, kontrol/*.jpg, ozet.jpg, rapor.csv, ayarlar.json
"""
import argparse
import csv
import json
from pathlib import Path

import cv2
import numpy as np

FX, FY, CX, CY = 525.0, 525.0, 319.5, 239.5   # TUM: ROS varsayılanı (kayıtlı derinlik için önerilen)
DEPTH_SCALE = 5000.0
RENK = {"zemin": (0, 200, 0), "engel": (0, 0, 230), "yok": (128, 128, 128), "dolgu": (255, 255, 0)}  # BGR


def read_list(p):
    rows = [l.split() for l in Path(p).read_text().splitlines() if l.strip() and not l.startswith("#")]
    return np.array([float(r[0]) for r in rows]), [r[1] for r in rows]


def quat_to_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Ayarlar:
    def __init__(self, a):
        self.__dict__.update(vars(a))


def backproject(depth_m):
    h, w = depth_m.shape
    u, v = np.meshgrid(np.arange(w), np.arange(h))
    rx, ry = (u - CX) / FX, (v - CY) / FY
    return np.stack([rx * depth_m, ry * depth_m, depth_m], -1), np.stack([rx, ry, np.ones_like(rx)], -1)


def esik(z, A):
    return A.esik_sabit + A.esik_k * z * z


def ransac_plane(P, down, A, rng):
    """P: (N,3) noktalar. Dönüş: (n birim, 'aşağı' yönlü; h = n·X düzlemde) ya da None."""
    if len(P) < 500:
        return None
    sub = P[rng.choice(len(P), min(A.ransac_ornek, len(P)), replace=False)]
    tri = sub[rng.integers(0, len(sub), (A.ransac_iter, 3))]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    nn = np.linalg.norm(n, axis=1)
    ok = nn > 1e-9
    n = n[ok] / nn[ok, None]
    n *= np.sign(n @ down)[:, None]                      # normal aşağıyı göstersin
    h = np.einsum("ij,ij->i", n, tri[ok, 0])             # kameradan düzleme uzaklık (aşağı yönde)
    good = (n @ down > np.cos(np.radians(A.max_egim))) & (h > A.h_min) & (h < A.h_max)
    if not good.any():
        return None
    n, h = n[good], h[good]
    d = np.abs(sub @ n.T - h)                             # (M, K)
    score = (d < esik(sub[:, 2:3], A)).sum(0)
    k = int(np.argmax(score))
    n, h = n[k], h[k]
    for _ in range(2):                                    # inceltme: inlier'lara SVD
        inl = P[np.abs(P @ n - h) < esik(P[:, 2], A)]
        if len(inl) < 500:
            return None
        c = inl.mean(0)
        _, _, vt = np.linalg.svd(inl - c, full_matrices=False)
        n2 = vt[2] * np.sign(vt[2] @ down)
        n, h = n2, float(n2 @ c)
    if n @ down < np.cos(np.radians(A.max_egim)) or not (A.h_min < h < A.h_max):
        return None
    inl_oran = float((np.abs(P @ n - h) < esik(P[:, 2], A)).mean())
    return n, h, inl_oran


def etiketle(depth_m, n, h, zmin, A):
    X, ray = backproject(depth_m)
    valid = depth_m > 0
    m = np.full(depth_m.shape, 255, np.uint8)
    dist = X @ n - h                                      # >0: düzlemin altında (n aşağı)
    thr = esik(depth_m, A)
    near = valid & (depth_m <= A.max_derinlik)
    m[near & (np.abs(dist) < thr)] = 1
    m[near & (dist <= -thr)] = 0                          # düzlemin üstünde -> engel
    # uzak (> max_derinlik) ama düzlemin açıkça üstünde (duvar, pano) -> engel; uzak alçak pikseller 255
    if A.uzak_engel_h > 0:
        far = valid & (depth_m > A.max_derinlik)
        m[far & (-dist > A.uzak_engel_h + thr)] = 0
    # (düzlemin eşikten fazla altı 255 kalır)

    # yakın-zemin doldurma
    rd = ray @ n
    with np.errstate(divide="ignore", invalid="ignore"):
        z_kes = np.where(rd > 1e-6, h / rd, np.inf)       # ray z=1 ölçekli -> kesişimin z'si
    aday = (~valid) & (z_kes > 0) & (z_kes < zmin)
    seri = np.zeros(m.shape, np.int32)                    # üstteki etiketli piksellerde ardışık zemin sayısı
    s = np.zeros(m.shape[1], np.int32)
    for r in range(m.shape[0]):
        seri[r] = s
        row = m[r]
        lab = row != 255
        s = np.where(lab, np.where(row == 1, s + 1, 0), s)
    dolgu = aday & (seri >= A.dolgu_n)
    m[dolgu] = 1

    if A.kenar > 0:                                       # zemin/engel sınır bandı
        k = np.ones((2 * A.kenar + 1, 2 * A.kenar + 1), np.uint8)
        band = cv2.dilate((m == 1).astype(np.uint8), k).astype(bool) & \
            cv2.dilate((m == 0).astype(np.uint8), k).astype(bool)
        m[band] = 255
    dolgu &= m == 1
    return m, dolgu


def overlay(bgr, m, dolgu):
    o = bgr.copy()
    for key, mask in (("zemin", (m == 1) & ~dolgu), ("engel", m == 0), ("yok", m == 255), ("dolgu", dolgu)):
        o[mask] = RENK[key]
    out = cv2.addWeighted(bgr, 0.55, o, 0.45, 0)
    y = 16
    for key, ad in (("zemin", "zemin"), ("dolgu", "yakin-zemin dolgu"), ("engel", "engel"), ("yok", "255")):
        cv2.rectangle(out, (6, y - 10), (18, y + 2), RENK[key], -1)
        cv2.putText(out, ad, (24, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
        y += 18
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dizi", required=True, help="TUM dizi klasörü (rgb.txt, depth.txt, [groundtruth.txt])")
    ap.add_argument("--cikis", required=True, help="çıkış kökü (repo dışında)")
    ap.add_argument("--haric", default="", help="atlanacak RGB damgalarının listesi (satır başına bir)")
    ap.add_argument("--max-dt", type=float, default=0.02, help="RGB-derinlik eşleşme sınırı (sn)")
    ap.add_argument("--max-derinlik", type=float, default=5.0, help="bundan uzak pikseller 255 (m; 0=kapalı)")
    ap.add_argument("--uzak-engel-h", type=float, default=0.3,
                    help="max-derinlik'ten uzak pikseller düzlemin bu kadar (+eşik) üstündeyse engel (m; 0=kapalı)")
    ap.add_argument("--kenar", type=int, default=3, help="zemin/engel sınır bandı yarıçapı (piksel; 0=kapalı)")
    ap.add_argument("--esik-sabit", type=float, default=0.02, help="düzlem eşiği sabiti (m)")
    ap.add_argument("--esik-k", type=float, default=0.0035, help="düzlem eşiği z² katsayısı (Kinect gürültüsü)")
    ap.add_argument("--max-egim", type=float, default=15.0, help="normal ile dünya-aşağı arası en büyük açı (°)")
    ap.add_argument("--h-min", type=float, default=0.3)
    ap.add_argument("--h-max", type=float, default=1.0)
    ap.add_argument("--h-sapma", type=float, default=0.05, help="kamera yüksekliği medyandan bu kadar saparsa atla (m)")
    ap.add_argument("--yakin", type=float, default=0.0, help="Kinect en yakın ölçüm (m); 0 = veriden kestir")
    ap.add_argument("--dolgu-n", type=int, default=3, help="doldurma için üstte gereken ardışık zemin pikseli")
    ap.add_argument("--ransac-iter", type=int, default=300)
    ap.add_argument("--ransac-ornek", type=int, default=4000)
    ap.add_argument("--kontrol-her", type=int, default=25, help="her N. işlenen karede kontrol görseli")
    ap.add_argument("--tohum", type=int, default=0)
    A = Ayarlar(ap.parse_args())
    if A.max_derinlik <= 0:
        A.max_derinlik = np.inf

    d = Path(A.dizi).expanduser()
    out = Path(A.cikis).expanduser() / d.name
    (out / "maskeler").mkdir(parents=True, exist_ok=True)
    (out / "kontrol").mkdir(exist_ok=True)
    rng = np.random.default_rng(A.tohum)

    t_rgb, f_rgb = read_list(d / "rgb.txt")
    t_dep, f_dep = read_list(d / "depth.txt")
    haric = set()
    if A.haric:
        haric = {l.strip() for l in Path(A.haric).read_text().splitlines() if l.strip()}
    gt = None
    if (d / "groundtruth.txt").exists():
        g = np.loadtxt(d / "groundtruth.txt", comments="#")
        gt = g[np.unique(g[:, 0], return_index=True)[1]]

    def down_at(t):
        if gt is None:
            return np.array([0.0, 1.0, 0.0]), np.nan
        i = int(np.clip(np.searchsorted(gt[:, 0], t), 1, len(gt) - 1))
        i = i if abs(gt[i, 0] - t) < abs(gt[i - 1, 0] - t) else i - 1
        return quat_to_R(gt[i, 4:8]).T @ np.array([0, 0, -1.0]), abs(gt[i, 0] - t)

    # 1. geçiş: düzlemler
    kayit = []
    for i, (t, f) in enumerate(zip(t_rgb, f_rgb)):
        stamp = Path(f).stem
        r = dict(rgb=stamp, durum="", dt_derinlik_ms=np.nan, gt_dt_ms=np.nan, h=np.nan, egim_deg=np.nan,
                 inlier=np.nan, min_derinlik=np.nan)
        j = int(np.argmin(np.abs(t_dep - t)))
        r["dt_derinlik_ms"] = abs(t_dep[j] - t) * 1000
        if stamp in haric:
            r["durum"] = "haric"
        elif r["dt_derinlik_ms"] > A.max_dt * 1000:
            r["durum"] = "derinlik_eslesmedi"
        else:
            dep = cv2.imread(str(d / f_dep[j]), cv2.IMREAD_UNCHANGED).astype(np.float32) / DEPTH_SCALE
            down, gdt = down_at(t)
            r["gt_dt_ms"] = gdt * 1000
            X, _ = backproject(dep)
            P = X[(dep > 0) & (dep <= min(A.max_derinlik, 4.0))]
            r["min_derinlik"] = float(dep[dep > 0].min()) if (dep > 0).any() else np.nan
            res = ransac_plane(P, down, A, rng)
            if res is None:
                r["durum"] = "duzlem_yok"
            else:
                n, h, inl = res
                r.update(durum="aday", h=h, inlier=inl, egim_deg=float(np.degrees(np.arccos(np.clip(n @ down, -1, 1)))),
                         _n=n, _j=j)
        kayit.append(r)
        if i % 200 == 0:
            print(f"  düzlem {i}/{len(t_rgb)}", flush=True)

    hs = np.array([r["h"] for r in kayit if r["durum"] == "aday"])
    h_med = float(np.median(hs))
    zmins = np.array([r["min_derinlik"] for r in kayit if np.isfinite(r["min_derinlik"])])
    zmin = A.yakin if A.yakin > 0 else float(np.median(zmins))
    print(f"kamera yüksekliği medyan {h_med:.3f} m | en yakın ölçüm (yakin) {zmin:.3f} m", flush=True)

    # 2. geçiş: maskeler
    toplam = dict(zemin=0, engel=0, yok=0, dolgu=0, piksel=0)
    kontrol = []
    islenen = 0
    for r, f in zip(kayit, f_rgb):
        if r["durum"] == "aday" and abs(r["h"] - h_med) > A.h_sapma:
            r["durum"] = "yukseklik_sapmasi"
        if r["durum"] != "aday":
            continue
        dep = cv2.imread(str(d / f_dep[r["_j"]]), cv2.IMREAD_UNCHANGED).astype(np.float32) / DEPTH_SCALE
        m, dolgu = etiketle(dep, r["_n"], r["h"], zmin, A)
        cv2.imwrite(str(out / "maskeler" / f"{r['rgb']}.png"), m)
        N = m.size
        r.update(durum="tamam", zemin=(m == 1).sum() / N, engel=(m == 0).sum() / N,
                 yok=(m == 255).sum() / N, dolgu=dolgu.sum() / N)
        for k in ("zemin", "engel", "yok", "dolgu"):
            toplam[k] += int(round(r[k] * N))
        toplam["piksel"] += N
        if islenen % A.kontrol_her == 0:
            bgr = cv2.imread(str(d / f))
            ov = overlay(bgr, m, dolgu)
            yazi = f"{r['rgb']}  h={r['h']:.3f}m  dolgu={r['dolgu'] * 100:.1f}%"  # sağ üst: alt şerit dolguyu örtmesin
            (tw, _), _ = cv2.getTextSize(yazi, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
            cv2.rectangle(ov, (634 - tw - 6, 4), (636, 22), (0, 0, 0), -1)
            cv2.putText(ov, yazi, (634 - tw - 2, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
            cv2.imwrite(str(out / "kontrol" / f"{r['rgb']}.jpg"), ov, [cv2.IMWRITE_JPEG_QUALITY, 90])
            kontrol.append(cv2.resize(ov, (320, 240), interpolation=cv2.INTER_AREA))
        islenen += 1

    if kontrol:
        cols = 6
        while len(kontrol) % cols:
            kontrol.append(np.zeros_like(kontrol[0]))
        sheet = np.vstack([np.hstack(kontrol[i:i + cols]) for i in range(0, len(kontrol), cols)])
        cv2.imwrite(str(out / "ozet.jpg"), sheet, [cv2.IMWRITE_JPEG_QUALITY, 85])

    alanlar = ["rgb", "durum", "dt_derinlik_ms", "gt_dt_ms", "h", "egim_deg", "inlier", "min_derinlik",
               "zemin", "engel", "yok", "dolgu"]
    with open(out / "rapor.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=alanlar, extrasaction="ignore")
        w.writeheader()
        for r in kayit:
            w.writerow({k: (f"{v:.4f}" if isinstance(v, float) else v) for k, v in r.items() if k in alanlar})
    durumlar = {}
    for r in kayit:
        durumlar[r["durum"]] = durumlar.get(r["durum"], 0) + 1
    P = max(toplam["piksel"], 1)
    ozet = dict(dizi=d.name, kare=len(kayit), durumlar=durumlar, kamera_yuksekligi_medyan_m=round(h_med, 4),
                yakin_m=round(zmin, 4),
                oranlar={k: round(toplam[k] / P, 4) for k in ("zemin", "engel", "yok", "dolgu")},
                ayarlar={k: (v if np.isfinite(v) else None) if isinstance(v, float) else v
                         for k, v in vars(A).items()},
                ic_parametreler=dict(fx=FX, fy=FY, cx=CX, cy=CY, olcek=DEPTH_SCALE))
    (out / "ayarlar.json").write_text(json.dumps(ozet, ensure_ascii=False, indent=2))
    print(json.dumps({k: ozet[k] for k in ("kare", "durumlar", "kamera_yuksekligi_medyan_m", "yakin_m", "oranlar")},
                     ensure_ascii=False))
    print(f"çıktı: {out}")


if __name__ == "__main__":
    main()
