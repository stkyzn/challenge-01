"""Pano kaydı: kartta VPU ile H.264 (v4l2h264enc), yoksa OpenCV mp4v (CPU).

Kart hattı:
  appsrc RGB → tiovxdlcolorconvert (RGB→NV12, donanım) → v4l2h264enc (VPU) → h264parse → mpegtsmux → filesink
Kareler gerçek zaman damgasıyla itilir (değişken kare hızı).
12 Ara 2026: v4l2h264enc EOS'u iletmiyor (hat sonuna EOS gelmiyor) → mp4mux dizini (moov) hiç yazılmıyor ve dosya
açılmıyordu. MPEG-TS dizin istemez: EOS gelmese de tüm kareler okunur (40/40; parçalı mp4 31/40). Bu yüzden VPU kaydı
her zaman .ts; .mp4 istenirse adı .ts'ye çevrilir (PC'de: ffmpeg -i x.ts -c copy x.mp4).
"""
import time

import cv2


def _gst():
    try:
        import gi
        gi.require_version("Gst", "1.0")
        from gi.repository import Gst
        Gst.init(None)
        gerek = ("appsrc", "tiovxdlcolorconvert", "v4l2h264enc", "h264parse", "mpegtsmux")
        return Gst if all(Gst.ElementFactory.find(e) for e in gerek) else None
    except (ImportError, ValueError):
        return None


class Kayit:
    def __init__(self, yol, hz):
        self.yol, self.hz = yol, hz
        self.Gst = _gst()
        if self.Gst and not yol.endswith(".ts"):
            self.yol = yol.rsplit(".", 1)[0] + ".ts"
        self.pipe = self.src = self.cv = None
        self.t0 = None
        self.tur = "VPU H.264 (MPEG-TS)" if self.Gst else "OpenCV mp4v"

    def _ac(self, w, h):
        if self.Gst:
            Gst = self.Gst
            self.pipe = Gst.parse_launch(
                f"appsrc name=src is-live=true format=time do-timestamp=false "
                f"caps=video/x-raw,format=RGB,width={w},height={h},framerate=0/1 "
                "! tiovxdlcolorconvert ! video/x-raw,format=NV12 ! v4l2h264enc ! h264parse ! mpegtsmux "
                f'! filesink location="{self.yol}"')
            self.src = self.pipe.get_by_name("src")
            if self.pipe.set_state(Gst.State.PLAYING) == Gst.StateChangeReturn.FAILURE:
                raise RuntimeError("kayıt hattı başlatılamadı")
        else:
            self.cv = cv2.VideoWriter(self.yol, cv2.VideoWriter_fourcc(*"mp4v"), round(self.hz), (w, h))

    def yaz(self, bgr):
        if self.pipe is None and self.cv is None:
            self._ac(bgr.shape[1], bgr.shape[0])
        if self.cv is not None:
            self.cv.write(bgr)
            return
        Gst = self.Gst
        now = time.monotonic()
        if self.t0 is None:
            self.t0 = now
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        buf = Gst.Buffer.new_wrapped(rgb.tobytes())
        buf.pts = int((now - self.t0) * Gst.SECOND)
        buf.duration = int(Gst.SECOND / self.hz)
        self.src.emit("push-buffer", buf)

    def kapat(self):
        if self.cv is not None:
            self.cv.release()
        if self.pipe is not None:
            Gst = self.Gst
            self.src.emit("end-of-stream")
            m = self.pipe.get_bus().timed_pop_filtered(2 * Gst.SECOND, Gst.MessageType.EOS | Gst.MessageType.ERROR)
            if m is not None and m.type == Gst.MessageType.ERROR:
                err, dbg = m.parse_error()
                print(f"kayıt hatası: {err.message}", flush=True)
            self.pipe.set_state(Gst.State.NULL)
            self.pipe = None
