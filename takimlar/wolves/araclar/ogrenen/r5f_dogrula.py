#!/usr/bin/env python3
"""MCU R5F öğrenicisini kartta gerçek örnek akışıyla sınar.

benzet.py --r5f-kurali --akis-yaz ile kaydedilen (fr1_floor sahte etiketli örnekleri) akışı R5F'e sırayla oynatır;
her güncellemede R5F'in döndürdüğü ağırlığı aynı kuralın Python sürümüyle karşılaştırır, R5F'in ölçtüğü SGD süresini
ve kendini denetleme isabetlerini yazar. Ağırlık yolu --cikti'ya yazılır; PC'de
`benzet.py ... --r5f-kurali --agirlik-oku <cikti>` ile bu ağırlıklarla mIoU ölçülür.

    sudo python3 araclar/ogrenen/r5f_dogrula.py akis_fr1.npz --cikti r5f_agirlik.npz
"""
import argparse, os, sys, time
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "src"))
from kroki.ogrenen import PyOgrenici, R5fOgrenici   # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("akis")
    ap.add_argument("--cikti", default="r5f_agirlik.npz")
    ap.add_argument("--cihaz", default=None)
    a = ap.parse_args()
    z = np.load(a.akis, allow_pickle=True)
    w0 = z["w0"]; oran, bag, sinir = float(z["oran"]), float(z["bag"]), float(z["sinir"])
    r5 = R5fOgrenici(w0, oran, bag, sinir, cihaz=a.cihaz)
    py = PyOgrenici(w0, oran, bag, sinir)
    print(f"R5F öğrenici: {r5.cihaz} | oran {oran} bag {bag} sinir {sinir} | {len(z['q'])} güncelleme", flush=True)
    yol, farklar, sgd, gidis, io, i0 = [], [], [], [], [], []
    for q, ol, y in zip(z["q"], z["olcek"], z["y"]):
        q = np.asarray(q, np.int8); ol = np.asarray(ol, np.float32); y = np.asarray(y, np.uint8)
        t0 = time.perf_counter()
        wr = r5.guncelle(q, ol, y)
        gidis.append((time.perf_counter() - t0) * 1e3)
        wp = py.guncelle(q, ol, y)
        yol.append(wr.copy())
        farklar.append(float(np.abs(wr - wp).max() / np.abs(wp).max()))
        sgd.append(r5.son["sgd_us"]); io.append(r5.son["isabet_once"]); i0.append(r5.son["isabet_w0"])
    r5.kapat()
    np.savez(a.cikti, w=np.array(yol, np.float32))
    print(f"R5F - Python ağırlık farkı (göreli, en büyük): {max(farklar):.2e}")
    print(f"R5F SGD süresi: ort {np.mean(sgd):.0f} us, en çok {max(sgd)} us ({len(z['q'][0])} örnek x 304)")
    print(f"Linux'tan gidiş-dönüş (örnekleri yolla + SGD + ağırlığı al): ort {np.mean(gidis):.1f} ms, en çok {max(gidis):.1f} ms")
    print(f"kendini denetleme (yeni örneklerde sahte etiket isabeti): w ort {np.mean(io):.3f}, w0 ort {np.mean(i0):.3f}")
    print(f"son kayma |w-w0|/|w0| = {r5.son['kayma']:.4f} | ağırlık yolu → {a.cikti}")


if __name__ == "__main__":
    sys.exit(main())
