#!/usr/bin/env python3
"""H1: VPU+MSC (GStreamer) vs CPU (OpenCV FFmpeg) — tek tek, sırayla çalışır."""
import os, re, subprocess, sys, time, resource

VIDEO = "/home/gemstone/videolar/pioneer_360.mp4"
N_CPU = os.cpu_count()


def stat():
    v = list(map(int, open("/proc/stat").readline().split()[1:]))
    idle = v[3] + v[4]
    return sum(v), idle


def sys_yuk(s0, s1):
    dt, di = s1[0] - s0[0], s1[1] - s0[1]
    return 100.0 * (dt - di) / dt * N_CPU  # % (tek çekirdek = 100)


def hw():
    pipe = (f"filesrc location={VIDEO} ! qtdemux ! h264parse ! v4l2h264dec "
            "! tiovxmultiscaler ! video/x-raw,format=NV12,width=512,height=288 "
            "! tiovxdlcolorconvert ! video/x-raw,format=RGB "
            "! fpsdisplaysink video-sink=fakesink text-overlay=false sync=false signal-fps-measurements=false")
    r0 = resource.getrusage(resource.RUSAGE_CHILDREN); s0 = stat(); t0 = time.perf_counter()
    p = subprocess.run(["timeout", "-s", "INT", "30", "gst-launch-1.0", "-e", "-v", *pipe.split()],
                       capture_output=True, text=True)
    t = time.perf_counter() - t0; s1 = stat(); r1 = resource.getrusage(resource.RUSAGE_CHILDREN)
    if p.returncode != 0:
        print("HW HATA", p.returncode, p.stdout[-800:], p.stderr[-800:]); sys.exit(1)
    m = re.findall(r"rendered: (\d+), dropped: (\d+), current: [\d.]+, average: ([\d.]+)", p.stdout)
    rend, drop, avg = m[-1]
    el = re.search(r"Execution ended after (\d+):(\d+):([\d.]+)", p.stdout)
    run = int(el[1]) * 3600 + int(el[2]) * 60 + float(el[3])
    cpu = (r1.ru_utime - r0.ru_utime) + (r1.ru_stime - r0.ru_stime)
    return dict(kare=int(rend), dusen=int(drop), fps=int(rend) / run, fps_sink=float(avg),
                surec_cpu=100 * cpu / t, sistem=sys_yuk(s0, s1), sure=t)


def cpu():
    import cv2
    cap = cv2.VideoCapture(VIDEO, cv2.CAP_FFMPEG)
    s0 = stat(); c0 = os.times(); t0 = time.perf_counter(); n = 0
    while True:
        ok, f = cap.read()
        if not ok:
            break
        f = cv2.resize(f, (512, 288), interpolation=cv2.INTER_LINEAR)
        f = cv2.cvtColor(f, cv2.COLOR_BGR2RGB)
        n += 1
    t = time.perf_counter() - t0; c1 = os.times(); s1 = stat()
    cpu = (c1.user - c0.user) + (c1.system - c0.system)
    return dict(kare=n, dusen=0, fps=n / t, fps_sink=float("nan"),
                surec_cpu=100 * cpu / t, sistem=sys_yuk(s0, s1), sure=t,
                ocv_threads=cv2.getNumThreads())


if __name__ == "__main__":
    tur = sys.argv[1]
    fn = hw if tur == "hw" else cpu
    for i in range(3):
        time.sleep(2)
        r = fn()
        print(tur, i, " ".join(f"{k}={v:.1f}" if isinstance(v, float) else f"{k}={v}" for k, v in r.items()), flush=True)
