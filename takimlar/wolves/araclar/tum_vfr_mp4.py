#!/usr/bin/env python3
"""TUM RGB-D dizisinden gerçek zaman damgalı, değişken kare hızlı (VFR) mp4 üretir.

Kare i = rgb.txt satırı i; PTS[i] = t[i] - t[0]. ffmpeg concat demuxer'a her kare için duration verilir.
B-kare yok (-bf 0): B-kareli dosyada mp4 edit list ~2 karelik PTS ofseti getiriyor ve kartta
v4l2h264dec hattın başında PTS'leri tekrarlıyor/karıştırıyordu (docs/olcumler.md).
Kullanım: python3 araclar/tum_vfr_mp4.py <tum_dizini> <cikis.mp4>
"""
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np


def main():
    d, out = Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve()
    rows = [l.split() for l in (d / "rgb.txt").read_text().splitlines() if l.strip() and not l.startswith("#")]
    t = np.array([float(r[0]) for r in rows])
    files = [d / r[1] for r in rows]
    dur = np.diff(t)
    dur = np.append(dur, np.median(dur))  # son kare: medyan aralık
    with tempfile.NamedTemporaryFile("w", suffix=".txt", delete=False) as f:
        f.write("ffconcat version 1.0\n")
        for p, du in zip(files, dur):
            f.write(f"file '{p}'\noption framerate 90000\nduration {du:.6f}\n")  # PNG zaman tabanı 1/25 yerine 1/90000
        f.write(f"file '{files[-1]}'\noption framerate 90000\n")  # concat son 'duration'ı yok sayar: son kare tekrar
        lst = f.name
    cmd = ["ffmpeg", "-y", "-v", "error", "-f", "concat", "-safe", "0", "-i", lst,
           "-fps_mode", "passthrough", "-frames:v", str(len(files)),
           "-c:v", "libx264", "-profile:v", "high", "-bf", "0", "-pix_fmt", "yuv420p", "-crf", "18",
           "-video_track_timescale", "90000", "-movflags", "+faststart", str(out)]
    subprocess.run(cmd, check=True)
    Path(lst).unlink()
    print(f"{out}: {len(files)} kare, {t[-1] - t[0] + dur[-1]:.2f} s")


if __name__ == "__main__":
    main()
