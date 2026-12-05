"""Video girişi: file:/v4l2:/url: kaynakları, aynı arayüz.

Arka uçlar: gst (kartta file:, VPU+MSC, PyGObject appsink) ve cv (OpenCV). auto: uygunsa gst, değilse cv.
"""
import re
import threading
import time

import cv2
import numpy as np


class VideoSource:
    backend = "cv"

    def __init__(self, cap, size, loop, pace=False):
        self.cap, self.size, self.loop = cap, size, loop
        self._file = pace  # dosya: PTS'ye göre gerçek zamanlı hızda oku (VFR uyumlu)
        self._t0 = None    # duvar saati - medya zamanı eşlemesi
        self.pos = None    # son karenin medya zamanı (sn, PTS); sadece file: için

    def read(self):
        """-> (ok, RGB uint8 kare (H, W, 3), time.monotonic())"""
        ok, bgr = self.cap.read()
        if not ok and self.loop:
            self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            self._t0 = None
            ok, bgr = self.cap.read()
        if not ok:
            return False, None, time.monotonic()
        if self._file:
            self.pos = self.cap.get(cv2.CAP_PROP_POS_MSEC) / 1000.0  # FFmpeg: karenin PTS'i
            now = time.monotonic()
            if self._t0 is None:
                self._t0 = now - self.pos
            wait = self._t0 + self.pos - now
            if wait > 0:
                time.sleep(wait)
            elif wait < -0.25:  # çok geride kaldıysa yeniden eşle (gecikme birikmesin)
                self._t0 = now - self.pos
        t = time.monotonic()
        bgr = cv2.resize(bgr, self.size, interpolation=cv2.INTER_AREA)
        return True, cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), t

    def close(self):
        self.cap.release()


_GST = None  # (Gst, GstApp) ya da False; ilk kullanımda doldurulur


def _gst_modules():
    """gi + TIOVX/VPU eklentileri varsa (Gst, GstApp), yoksa None."""
    global _GST
    if _GST is None:
        try:
            import gi
            gi.require_version("Gst", "1.0")
            gi.require_version("GstApp", "1.0")
            from gi.repository import Gst, GstApp
            Gst.init(None)
            need = ("v4l2h264dec", "tiovxmultiscaler", "tiovxdlcolorconvert")
            _GST = (Gst, GstApp) if all(Gst.ElementFactory.find(e) for e in need) else False
        except (ImportError, ValueError):
            _GST = False
    return _GST or None


class GstVideoSource:
    """file: kaynağı için VPU (v4l2h264dec) + MSC (tiovxmultiscaler) hattı, appsink'ten RGB okur."""

    backend = "gst"

    def __init__(self, path, size, loop):
        Gst, _ = _gst_modules()
        self._Gst, self.size, self.loop = Gst, size, loop
        w, h = size
        desc = (
            f'filesrc location="{path}" ! qtdemux ! h264parse ! v4l2h264dec '
            f"! tiovxmultiscaler ! video/x-raw,format=NV12,width={w},height={h} "
            "! tiovxdlcolorconvert ! video/x-raw,format=RGB "
            "! appsink name=sink sync=true max-buffers=1 drop=true emit-signals=false")
        self.pos = None  # son karenin medya zamanı (sn, buffer PTS)
        self.pipe = Gst.parse_launch(desc)
        self.sink = self.pipe.get_by_name("sink")
        self.bus = self.pipe.get_bus()
        if self.pipe.set_state(Gst.State.PLAYING) == Gst.StateChangeReturn.FAILURE:
            self.close()
            raise RuntimeError(f"gst hattı başlatılamadı: {path}")

    def _check_bus(self):
        Gst = self._Gst
        msg = self.bus.pop_filtered(Gst.MessageType.ERROR)
        if msg:
            err, dbg = msg.parse_error()
            raise RuntimeError(f"gst hatası: {err.message} ({dbg})")

    def read(self):
        """-> (ok, RGB uint8 kare (H, W, 3), time.monotonic())"""
        Gst = self._Gst
        while True:
            self._check_bus()
            sample = self.sink.try_pull_sample(Gst.SECOND)
            if sample is not None:
                break
            if self.sink.is_eos():
                if not self.loop:
                    return False, None, time.monotonic()
                self.pipe.seek_simple(Gst.Format.TIME,
                                      Gst.SeekFlags.FLUSH | Gst.SeekFlags.KEY_UNIT, 0)
            # zaman aşımı (EOS değil): tekrar dene
        t = time.monotonic()
        caps = sample.get_caps().get_structure(0)
        w, h = caps.get_value("width"), caps.get_value("height")
        buf = sample.get_buffer()
        if buf.pts != Gst.CLOCK_TIME_NONE:
            # akış zamanı: mp4 edit list ofsetini segment hesaba katar (ham PTS katmaz)
            st = sample.get_segment().to_stream_time(Gst.Format.TIME, buf.pts)
            self.pos = (st if st != Gst.CLOCK_TIME_NONE else buf.pts) / Gst.SECOND
        ok, info = buf.map(Gst.MapFlags.READ)
        if not ok:
            return False, None, t
        try:
            data = np.frombuffer(info.data, np.uint8)
            stride = data.size // h  # RGB satır adımı (hizalama dolgusu olabilir)
            frame = data[: stride * h].reshape(h, stride)[:, : w * 3].reshape(h, w, 3).copy()
        finally:
            buf.unmap(info)
        return True, frame, t

    def close(self):
        if self.pipe is not None:
            self.pipe.set_state(self._Gst.State.NULL)
            self.pipe = None


def open_source(spec, size=(512, 288), backend="auto", loop=False):
    kind, _, arg = spec.partition(":")
    if backend not in ("auto", "gst", "cv"):
        raise ValueError(f"bilinmeyen arka uç: {backend} (auto/gst/cv)")
    gst_ok = kind == "file" and _gst_modules() is not None
    if backend == "gst" and not gst_ok:
        raise RuntimeError("gst arka ucu yalnızca file: kaynağıyla ve gi + v4l2h264dec + "
                           "tiovxmultiscaler + tiovxdlcolorconvert varken (kartta) kullanılabilir")
    if gst_ok and backend in ("auto", "gst"):
        return GstVideoSource(arg, tuple(size), loop)
    if kind == "file":
        cap = cv2.VideoCapture(arg)
    elif kind == "v4l2":
        m = re.search(r"(\d+)$", arg)
        if not m:
            raise ValueError(f"v4l2 cihaz numarası yok: {arg}")
        cap = cv2.VideoCapture(int(m.group(1)), cv2.CAP_V4L2)
    elif kind == "url":
        cap = cv2.VideoCapture(arg)
    else:
        raise ValueError(f"bilinmeyen kaynak: {spec} (file:/v4l2:/url:)")
    if not cap.isOpened():
        raise RuntimeError(f"kaynak açılamadı: {spec}")
    return VideoSource(cap, tuple(size), loop and kind == "file", pace=kind == "file")


class LatestFrame:
    """Arka planda sürekli okur; sadece en son kareyi tutar (eski kare biriktirmez)."""

    def __init__(self, source):
        self.source = source
        self._lock = threading.Lock()
        self._frame, self._ts, self._n, self._pos = None, 0.0, 0, None
        self._run = True
        self._th = threading.Thread(target=self._loop, daemon=True)
        self._th.start()

    def _loop(self):
        while self._run:
            ok, frame, ts = self.source.read()
            if not ok:
                self._run = False
                break
            with self._lock:
                self._frame, self._ts, self._n = frame, ts, self._n + 1
                self._pos = getattr(self.source, "pos", None)

    @property
    def alive(self):
        return self._run

    def get(self):
        """-> (kare, zaman_damgasi, kare_no, medya_zamani); henüz kare yoksa (None, 0.0, 0, None).

        medya_zamani: file: kaynağında karenin videodaki zamanı (sn); IMU hizalaması bununla yapılır.
        """
        with self._lock:
            return self._frame, self._ts, self._n, self._pos

    def stop(self):
        self._run = False
        self._th.join(timeout=1)
        self.source.close()
