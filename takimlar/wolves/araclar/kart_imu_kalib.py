"""Kart IMU'su ↔ kamera dönüşünü ölçer (2 serbestlik derecesi: aşağı yönü hizalanır) → config/kroki.yaml → kart_imu.

Kamera karta rijit takıldıktan sonra BİR KEZ yapılır (takma açısı değişirse tekrar):
  1. Kartta: sudo imu/imu-udp --udp 127.0.0.1        (ayrı terminal; manyetometre kalibrasyonunu tamamlayın)
  2. Düzeneği düz zemine koyun, kameranın eğimini telefonun eğim ölçeriyle ölçün (ufkun altına bakış, derece).
  3. Kartta: PYTHONPATH=src python3 araclar/kart_imu_kalib.py --egim <derece> [--yuvarlanma 0] --yaz
Düzenek 3 sn kıpırdamamalı. Yöntem: IMU ekseninde ölçülen aşağı yönünü, kamera çerçevesinde beklenen aşağı yönüne
götüren en küçük dönüş (Rodrigues). Dikey eksen etrafındaki dönüş bu yöntemle belirlenemez; eğim için gerekmez.
"""
import argparse
import sys
import time
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from kroki.app import g_sabit                      # noqa: E402
from kroki.sources.imu import KartImu             # noqa: E402

KOK = Path(__file__).resolve().parents[1]


def en_kucuk_donus(a, b):
    """a'yı b'ye götüren en küçük dönüş (ikisi de birim vektör)."""
    v, c = np.cross(a, b), float(np.dot(a, b))
    if c < -0.999999:
        raise SystemExit("vektörler zıt yönlü: eksen eşlemesini kontrol edin")
    V = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + V + V @ V / (1 + c)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--egim", type=float, required=True, help="kameranın ufkun altına bakış açısı (derece)")
    ap.add_argument("--yuvarlanma", type=float, default=0.0)
    ap.add_argument("--sure", type=float, default=3.0)
    ap.add_argument("--port", type=int, default=5005)
    ap.add_argument("--yaz", action="store_true", help="sonucu config/kroki.yaml'a yaz")
    a = ap.parse_args()

    imu = KartImu(a.port)
    imu.bekle()
    ornek, bitis = [], time.monotonic() + a.sure
    while time.monotonic() < bitis:
        ornek.append(imu.asagi())
        time.sleep(0.01)
    imu.kapat()
    d = np.array(ornek)
    ort = d.mean(0) / np.linalg.norm(d.mean(0))
    sacilma = np.degrees(np.arccos(np.clip(d @ ort / np.linalg.norm(d, axis=1), -1, 1))).max()
    print(f"{len(d)} örnek | aşağı (IMU ekseni) {np.round(ort, 4).tolist()} | en büyük sapma {sacilma:.2f}°")
    if sacilma > 1.0:
        print("UYARI: düzenek kıpırdamış olabilir (sapma > 1°); tekrarlayın.")
    R = en_kucuk_donus(ort, g_sabit(a.egim, a.yuvarlanma))
    print("R_cam_imu =", np.round(R, 6).tolist())
    if a.yaz:
        yol = KOK / "config" / "kroki.yaml"
        c = yaml.safe_load(yol.read_text())
        c["kart_imu"] = {"R_cam_imu": np.round(R, 6).tolist(), "olculdu": True,
                         "aciklama": f"g_kamera = R_cam_imu @ asagi_imu (KartImu.asagi); araclar/kart_imu_kalib.py, "
                                     f"eğim {a.egim}°, yuvarlanma {a.yuvarlanma}°, {time.strftime('%Y-%m-%d')}"}
        yol.write_text(yaml.safe_dump(c, allow_unicode=True, sort_keys=False))
        print(f"yazıldı: {yol}")


if __name__ == "__main__":
    main()
