"""KROKİ 3D simülasyonu — PC sunucusu (yalnızca Python standart kütüphanesi).

  - GET  /            simülasyon sayfası (index.html, sim.js)
  - POST /kare        tarayıcı: robot kamerasının JPEG'i; başlıklar X-Poz "x,y,yaw" (m, rad), X-Zaman (sn), X-Egim (°)
  - GET  /kare?son=N  kart (araclar/app_sim.py): N'den yeni kare gelene dek en çok 1 sn bekler; yoksa 204
  - GET  /ayar        sayfa: kartın yayın adresi, kart kare çekiyor mu, robotun gerçek pozu
  - POST /veri        sayfa (?veri=N): etiketli ölçüm karesi; X-Ad dosya adı → --veri-dizin altına yazılır
Başlatıcı: araclar/sim_baslat.sh (sunucu + kartta app_sim.py). Tek başına:
  python3 araclar/sim/sunucu.py --port 8090 --kart http://192.168.7.2:8080
"""
import argparse
import json
import re
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qsl, urlsplit

KLASOR = Path(__file__).resolve().parent
TURLER = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8", ".css": "text/css"}


class Durum:
    def __init__(self):
        self.kosul = threading.Condition()
        self.kare, self.basliklar, self.sira = None, {}, 0
        self.son_cekim = 0.0          # kartın son kare isteği (time.monotonic)
        self.cekilen = 0


def isleyici(d, kart, veri_dizin=None):
    class H(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *a):
            pass

        def _gonder(self, kod, govde=b"", tur="application/json", ek=None):
            self.send_response(kod)
            self.send_header("Content-Type", tur)
            self.send_header("Content-Length", str(len(govde)))
            self.send_header("Cache-Control", "no-cache")
            for k, v in (ek or {}).items():
                self.send_header(k, v)
            self.end_headers()
            if govde:
                self.wfile.write(govde)

        def do_POST(self):
            yol = urlsplit(self.path).path
            govde = self.rfile.read(int(self.headers.get("Content-Length", 0)))
            if yol == "/veri" and veri_dizin is not None:
                ad = self.headers.get("X-Ad", "")
                if not re.fullmatch(r"[A-Za-z0-9_.-]{1,80}", ad):
                    return self._gonder(400)
                (veri_dizin / ad).write_bytes(govde)
                return self._gonder(200, b"{}")
            if yol != "/kare":
                return self._gonder(404)
            with d.kosul:
                d.sira += 1
                d.kare = govde
                d.basliklar = {"X-Sira": str(d.sira), "X-Poz": self.headers.get("X-Poz", "0,0,0"),
                               "X-Zaman": self.headers.get("X-Zaman", "0"), "X-Egim": self.headers.get("X-Egim", "15")}
                d.kosul.notify_all()
            self._gonder(200, json.dumps({"sira": d.sira}).encode())

        def do_GET(self):
            y = urlsplit(self.path)
            if y.path == "/kare":
                son = int(dict(parse_qsl(y.query)).get("son", 0))
                d.son_cekim = time.monotonic()
                with d.kosul:
                    d.kosul.wait_for(lambda: d.sira > son and d.kare is not None, timeout=1.0)
                    kare, bas = d.kare, dict(d.basliklar)
                    yeni = d.sira > son and kare is not None
                if not yeni:
                    return self._gonder(204)
                d.cekilen += 1
                return self._gonder(200, kare, "image/jpeg", bas)
            if y.path == "/ayar":
                return self._gonder(200, json.dumps({
                    "kart": kart, "kart_cekiyor": time.monotonic() - d.son_cekim < 2.0,
                    "gonderilen": d.sira, "cekilen": d.cekilen,
                    "robot_poz": d.basliklar.get("X-Poz")}).encode())
            ad = "index.html" if y.path in ("/", "") else y.path.lstrip("/")
            dosya = (KLASOR / ad).resolve()
            if dosya.parent != KLASOR or not dosya.is_file() or dosya.suffix not in TURLER:
                return self._gonder(404)
            self._gonder(200, dosya.read_bytes(), TURLER[dosya.suffix])

    return H


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8090)
    ap.add_argument("--kart", default="http://192.168.7.2:8080", help="kartın yayın + API adresi")
    ap.add_argument("--veri-dizin", default="", help="sayfanın ?veri=N ile ürettiği etiketli kareler buraya")
    a = ap.parse_args()
    vd = None
    if a.veri_dizin:
        vd = Path(a.veri_dizin).expanduser()
        vd.mkdir(parents=True, exist_ok=True)
    srv = ThreadingHTTPServer(("0.0.0.0", a.port), isleyici(Durum(), a.kart, vd))
    srv.daemon_threads = True
    print(f"simülasyon sayfası: http://localhost:{a.port}/  (kart: {a.kart})", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
