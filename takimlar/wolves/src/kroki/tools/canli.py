"""Canlı zemin segmentasyonu: video → TIDL modeli (kroki_seg) → renkli maske + FPS.

Model: model/kroki_seg.onnx (girdi uint8 1x3x288x512 RGB, çıktı uint8 1x1x288x512: 0 engel, 1 zemin)
       + model/artifacts/ (training/tidl_derle.py, SDK 11.00).
Kartta TIDLExecutionProvider (C7x/MMA); --cpu ile yalnızca ARM (karşılaştırma için).

Görüntüleme (kartta ekran yok):
  --yayin PORT : MJPEG yayını; PC tarayıcısında http://192.168.7.2:PORT/ açılır.
  --kayit DOSYA: maskeli videoyu dosyaya yazar.
  --headless   : yalnızca her saniye terminal satırı.

Örnek (kartta, root + /opt/t3-edgeai-env):
  timeout -s INT 120 python3 -m kroki.tools.canli --source file:/home/gemstone/videolar/pioneer_360.mp4 \
      --loop --yayin 8080 --sure 100
"""
import argparse
import json
import signal
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qsl, urlsplit
from pathlib import Path

import cv2
import numpy as np

from kroki.sources.video import LatestFrame, open_source

KOK = Path(__file__).resolve().parents[3]
RENK = np.array([[230, 40, 40], [40, 200, 40]], np.uint8)  # RGB: 0 engel kırmızı, 1 zemin yeşil
_dur = False


def _sinyal(_s, _f):
    global _dur
    _dur = True


def oturum(onnx_yol, artifacts, cpu):
    import onnxruntime as rt
    so = rt.SessionOptions()
    so.log_severity_level = 3
    if cpu:
        return rt.InferenceSession(onnx_yol, providers=["CPUExecutionProvider"], sess_options=so)
    s = rt.InferenceSession(onnx_yol, providers=["TIDLExecutionProvider", "CPUExecutionProvider"],
                            provider_options=[{"tidl_tools_path": "null", "artifacts_folder": artifacts,
                                              "core_number": 1}, {}], sess_options=so)
    if "TIDLExecutionProvider" not in s.get_providers():
        raise RuntimeError("TIDLExecutionProvider açılamadı (root + source /opt/t3-edgeai-env gerekli)")
    return s


class Yayin:
    """En son JPEG'i multipart/x-mixed-replace (MJPEG) olarak sunar.
    api: {"/yol": fonksiyon(sorgu sözlüğü) -> sözlük}; bu yollar JSON döner (CORS açık: simülasyon sayfası
    başka adresten okur). Yayın döngüsü durma bayrağını api["_dur"]() ile de sorar (kroki.app'in kendi bayrağı)."""

    def __init__(self, port, api=None):
        self.jpg, self.kosul = None, threading.Condition()
        self.api = dict(api or {})
        dur_mu = self.api.pop("_dur", lambda: False)
        yayin = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                yol = urlsplit(self.path)
                if yol.path in yayin.api:
                    try:
                        govde = json.dumps(yayin.api[yol.path](dict(parse_qsl(yol.query)))).encode()
                        kod = 200
                    except Exception as e:          # API hatası yayını düşürmesin
                        govde, kod = json.dumps({"hata": str(e)}).encode(), 400
                    self.send_response(kod)
                    self.send_header("Content-Type", "application/json")
                    self.send_header("Access-Control-Allow-Origin", "*")
                    self.send_header("Cache-Control", "no-cache")
                    self.send_header("Content-Length", str(len(govde)))
                    self.end_headers()
                    self.wfile.write(govde)
                    return
                if yol.path != "/":
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=kare")
                self.send_header("Cache-Control", "no-cache")
                self.end_headers()
                try:
                    while not _dur and not dur_mu():
                        with yayin.kosul:
                            yayin.kosul.wait(1.0)
                            j = yayin.jpg
                        if j is None:
                            continue
                        self.wfile.write(b"--kare\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                         + str(len(j)).encode() + b"\r\n\r\n" + j + b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    pass

        self.srv = ThreadingHTTPServer(("0.0.0.0", port), H)
        self.srv.daemon_threads = True
        threading.Thread(target=self.srv.serve_forever, daemon=True).start()

    def gonder(self, bgr):
        ok, j = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if ok:
            with self.kosul:
                self.jpg = j.tobytes()
                self.kosul.notify_all()

    def kapat(self):
        self.srv.shutdown()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--source", required=True)
    ap.add_argument("--backend", default="auto", choices=("auto", "gst", "cv"))
    ap.add_argument("--loop", action="store_true", help="dosya bitince başa sar")
    ap.add_argument("--onnx", default=str(KOK / "model" / "kroki_seg.onnx"))
    ap.add_argument("--artifacts", default=str(KOK / "model" / "artifacts"))
    ap.add_argument("--cpu", action="store_true", help="TIDL yerine yalnızca ARM CPU")
    ap.add_argument("--yayin", type=int, default=0, help="MJPEG yayın portu (0 = kapalı)")
    ap.add_argument("--kayit", default="", help="maskeli videoyu bu dosyaya yaz")
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--sure", type=float, default=0.0, help="saniye sonra çık (0 = sınırsız)")
    a = ap.parse_args()

    signal.signal(signal.SIGINT, _sinyal)
    signal.signal(signal.SIGTERM, _sinyal)
    sess = oturum(a.onnx, a.artifacts, a.cpu)
    giris = sess.get_inputs()[0].name
    H, W = sess.get_inputs()[0].shape[2:]
    print(f"model {Path(a.onnx).name} {W}x{H} | sağlayıcı {sess.get_providers()[0]}", flush=True)

    etiket = "TIDL" if sess.get_providers()[0].startswith("TIDL") else "CPU"
    src = open_source(a.source, size=(W, H), backend=a.backend, loop=a.loop)
    print(f"kaynak={a.source} arka_uc={src.backend}", flush=True)
    lf = LatestFrame(src)
    yayin = Yayin(a.yayin) if a.yayin else None
    if yayin:
        print(f"yayın: http://<kart-ip>:{a.yayin}/  (USB-C: http://192.168.7.2:{a.yayin}/)", flush=True)
    yazici = None
    son_n, atlanan, sayac = 0, 0, 0
    sureler = {"model": [], "toplam": []}
    zemin_orani = []
    t_bas = t0 = time.monotonic()
    fps = 0.0
    try:
        while lf.alive and not _dur:
            if a.sure and time.monotonic() - t_bas >= a.sure:
                break
            frame, ts, n, _ = lf.get()
            if n == son_n:
                time.sleep(0.001)
                continue
            atlanan += n - son_n - 1 if son_n else 0
            son_n = n
            t1 = time.monotonic()
            x = np.ascontiguousarray(frame.transpose(2, 0, 1)[None])
            m = sess.run(None, {giris: x})[0].reshape(H, W)
            t2 = time.monotonic()
            sureler["model"].append((t2 - t1) * 1000)
            zemin_orani.append(float(m.mean()))
            if yayin or a.kayit or not a.headless:
                renkli = RENK[np.minimum(m, 1)]
                img = cv2.addWeighted(frame, 0.55, renkli, 0.45, 0)
                bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
                ms = sureler["model"][-1]
                cv2.putText(bgr, f"{fps:4.1f} FPS | model {ms:4.1f} ms | {etiket}",
                            (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
                if yayin:
                    yayin.gonder(bgr)
                if a.kayit:
                    if yazici is None:
                        yazici = cv2.VideoWriter(a.kayit, cv2.VideoWriter_fourcc(*"mp4v"), 15, (W, H))
                    yazici.write(bgr)
                if not a.headless and not yayin and not a.kayit:
                    cv2.imshow("kroki canli", bgr)
                    if cv2.waitKey(1) & 0xFF == ord("q"):
                        break
            sureler["toplam"].append((time.monotonic() - t1) * 1000)
            sayac += 1
            now = time.monotonic()
            if now - t0 >= 1.0:
                fps = sayac / (now - t0)
                md, tp = sureler["model"], sureler["toplam"]
                print(f"t={now - t_bas:5.1f}s {fps:5.1f} FPS | model ort {np.mean(md):5.1f} / maks {np.max(md):5.1f} ms"
                      f" | kare işi {np.mean(tp):5.1f} ms | atlanan {atlanan} | zemin %{np.mean(zemin_orani) * 100:4.1f}",
                      flush=True)
                sayac, t0, zemin_orani = 0, now, []
                sureler = {"model": [], "toplam": []}
    finally:
        lf.stop()
        if yayin:
            yayin.kapat()
        if yazici is not None:
            yazici.release()
        if not a.headless and not yayin and not a.kayit:
            cv2.destroyAllWindows()
        print(f"bitti: toplam kare {son_n}, atlanan {atlanan}", flush=True)


if __name__ == "__main__":
    main()
