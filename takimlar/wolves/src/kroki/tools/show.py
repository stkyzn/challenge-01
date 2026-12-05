"""Kaynağı gösterir: ekran/kaynak FPS, atlanan kare, kare yaşı. Çıkış: q (pencere) ya da Ctrl+C / SIGINT.

--headless: pencere açmaz, her saniye terminale tek satır yazar (kartta kullanım için).
"""
import argparse
import signal
import time

import cv2

from kroki.sources.imu import CsvImu
from kroki.sources.video import LatestFrame, open_source

_dur = False


def _sigint(_sig, _frm):
    global _dur
    _dur = True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--source", required=True)
    ap.add_argument("--backend", default="auto", choices=("auto", "gst", "cv"))
    ap.add_argument("--headless", action="store_true", help="pencere açma, her saniye terminale yaz")
    ap.add_argument("--sure", type=float, default=0.0, help="bu kadar saniye sonra çık (0 = sınırsız)")
    ap.add_argument("--imu", default="", help="TUM dizini (accelerometer.txt + rgb.txt): kareye hizalı ivmeyi yaz")
    ap.add_argument("--gecikme", type=float, default=0.0, help="kare başına yapay işlem süresi (sn)")
    a = ap.parse_args()

    signal.signal(signal.SIGINT, _sigint)  # timeout -s INT: hattı finally içinde temiz kapat
    signal.signal(signal.SIGTERM, _sigint)
    imu = CsvImu(a.imu) if a.imu else None
    src = open_source(a.source, backend=a.backend)
    print(f"kaynak={a.source} arka_uc={src.backend}", flush=True)
    lf = LatestFrame(src)
    last_n, atlanan, shown, n0 = 0, 0, 0, 0
    yaslar = []
    t_bas = t0 = time.monotonic()
    ekran_fps = kaynak_fps = 0.0
    try:
        while lf.alive and not _dur:
            if a.sure and time.monotonic() - t_bas >= a.sure:
                break
            frame, ts, n, pos = lf.get()
            if n == last_n:  # aynı kareyi iki kez işleme
                time.sleep(0.002)
                continue
            atlanan += n - last_n - 1 if last_n else 0
            last_n = n
            shown += 1
            if a.gecikme:
                time.sleep(a.gecikme)
            now = time.monotonic()
            yas = (now - ts) * 1000
            yaslar.append(yas)
            if now - t0 >= 1.0:
                ekran_fps, kaynak_fps = shown / (now - t0), (n - n0) / (now - t0)
                if a.headless:
                    print(f"t={now - t_bas:5.1f}s islenen {ekran_fps:5.1f} | kaynak {kaynak_fps:5.1f} FPS"
                          f" | atlanan {atlanan} | yas ort {sum(yaslar) / len(yaslar):.1f}"
                          f" / maks {max(yaslar):.1f} ms", flush=True)
                    if imu is not None and pos is not None:
                        s = imu.for_media_time(pos)
                        ax, ay, az = s.accel
                        print(f"   imu: pos {pos:6.3f}s kare {s.frame:4d} tum {s.t:.3f}"
                              f" | a = ({ax:+.3f}, {ay:+.3f}, {az:+.3f}) m/s² | bosluk {s.gap * 1000:.1f} ms"
                              f" | pts_hata {s.pts_err * 1000:.3f} ms",
                              flush=True)
                shown, n0, t0, yaslar = 0, n, now, []
            if a.headless:
                continue
            img = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
            txt = f"ekran {ekran_fps:.1f} | kaynak {kaynak_fps:.1f} FPS | atlanan {atlanan} | yas {yas:.0f} ms"
            cv2.putText(img, txt, (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
            cv2.imshow("kroki", img)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    finally:
        lf.stop()
        if not a.headless:
            cv2.destroyAllWindows()
        print(f"bitti: toplam kare {last_n}, atlanan {atlanan}", flush=True)


if __name__ == "__main__":
    main()
