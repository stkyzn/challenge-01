#!/usr/bin/env python3
"""DMPAC-DOF (tiovxdof) çıktısını Python'a alır, çözer ve OpenCV Lucas–Kanade akışıyla karşılaştırır (kartta).

Hat (8 Ara 2026, kartta denendi; TI öğelerinin hiçbiri GRAY8 üretmediği için NV12 → GRAY8 videoconvert ile, yalnızca Y düzlemi):
  filesrc ! qtdemux ! h264parse ! v4l2h264dec ! tiovxmultiscaler ! NV12 WxH ! videoconvert ! GRAY8 ! tee g
    g. ! appsink gri                                  (karşılaştırma için gri kare)
    g. ! tiovxpyramid ! tee t ; t. ! tiovxdelay delay-size=1 ! dof.delayed_sink ; t. ! dof.sink ; tiovxdof ! appsink dof

Piksel biçimi (VX_DF_IMAGE_U32; TI TIOVX belgesi tivxDmpacDofNode "32bit encoding format"):
  [3:0] güven (0–15) | [15:4] dikey akış, 7 bit işaretli tamsayı + 4 bit kesir | [31:16] yatay akış, 9 bit işaretli + 4 bit kesir
  İkiye tümleyen ve yön (mevcut→referans mı, tersi mi) belgede yazmıyor: bu araç LK ile 4 yorumu sınar.

    PYTHONPATH=src timeout -s INT 120 python3 araclar/dof_dogrula.py /home/gemstone/videolar/pioneer_360.mp4 --kare 300
"""
import argparse
import faulthandler
import time

import cv2
import numpy as np


def dof_coz(buf_bytes, W, H):
    """Ham tampon → (vx, vy, guven): float32 piksel, uint8. İkiye tümleyen Q.4 varsayımı."""
    w = np.frombuffer(buf_bytes, np.uint32)
    stride = w.size // H
    w = w[: stride * H].reshape(H, stride)[:, :W]
    guven = (w & 0xF).astype(np.uint8)
    vy = (w & 0xFFF0).astype(np.uint16).view(np.int16).astype(np.float32) / 256.0
    vx = (w >> 16).astype(np.uint16).view(np.int16).astype(np.float32) / 16.0
    return vx, vy, guven


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("video")
    ap.add_argument("--boyut", default="512x288")
    ap.add_argument("--kare", type=int, default=300)
    ap.add_argument("--bekci", type=float, default=0, help="sn sonra yığın dökümüyle çık (takılma teşhisi)")
    ap.add_argument("--kapanis", choices=("sona", "eos"), default="sona",
                    help="sona: videonun sonuna kadar boşalt (güvenli); eos: EOS gönder, akarken boşalt (yarıda kapatma denemesi)")
    ap.add_argument("--dof-ayar", default="", help="tiovxdof özellikleri, ör. 'median-filter-enable=false'")
    a = ap.parse_args()
    W, H = map(int, a.boyut.split("x"))
    if a.bekci:
        faulthandler.dump_traceback_later(a.bekci, exit=False)  # takılırsa nerede olduğunu yaz (süreci öldürme: TIOVX kilitlenir)

    import gi
    gi.require_version("Gst", "1.0")
    gi.require_version("GstApp", "1.0")
    from gi.repository import Gst, GstApp  # noqa: F401  (GstApp: appsink.try_pull_sample)
    Gst.init(None)
    desc = (
        f'filesrc location="{a.video}" ! qtdemux ! h264parse ! v4l2h264dec '
        f"! tiovxmultiscaler ! video/x-raw,format=NV12,width={W},height={H} ! videoconvert ! video/x-raw,format=GRAY8 "
        "! tee name=g "
        "g. ! queue ! appsink name=gri sync=false max-buffers=200 drop=true "
        "g. ! queue ! tiovxpyramid ! tee name=t "
        "t. ! queue ! tiovxdelay delay-size=1 ! dof.delayed_sink "
        "t. ! queue ! dof.sink "
        f"tiovxdof name=dof {a.dof_ayar} ! appsink name=dofs sync=false max-buffers=200 drop=true")
    pipe = Gst.parse_launch(desc)
    s_gri, s_dof = pipe.get_by_name("gri"), pipe.get_by_name("dofs")
    pipe.set_state(Gst.State.PLAYING)

    def cek(sink):
        smp = sink.try_pull_sample(2 * Gst.SECOND)
        if smp is None:
            return None
        buf = smp.get_buffer()
        ok, info = buf.map(Gst.MapFlags.READ)
        try:
            veri = bytes(info.data)
        finally:
            buf.unmap(info)
        return buf.pts, veri

    gri = {}            # pts → gri kare
    hatalar = {"ileri@mevcut (f = p1-p0)": [], "geri@mevcut (f = p0-p1)": [],
               "ileri@onceki": [], "geri@onceki": []}
    guvenler, coz_ms, n, ilk_pts = [], [], 0, None
    kayit = []           # (güven, dlk_x, dlk_y, f_x, f_y, aralık_ms, fgec_x, fgec_y): fgec = bir sonraki DOF karesi aynı noktada
    bekleyen = None      # (u, v, satırlar): bir sonraki DOF karesinde aynı noktalardan okunacak (gecikme sınaması)
    lk = dict(winSize=(21, 21), maxLevel=3, criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01))
    onceki_pts = None
    try:
        while n < a.kare:
            d = cek(s_dof)
            if d is None:
                break
            pts, ham = d
            while pts not in gri:                       # gri tarafı DOF'tan geride kalmasın
                g = cek(s_gri)
                if g is None:
                    break
                gri[g[0]] = np.frombuffer(g[1], np.uint8)[: W * H].reshape(H, W).copy() \
                    if len(g[1]) == W * H else np.frombuffer(g[1], np.uint8).reshape(H, -1)[:, :W].copy()
            if pts not in gri:
                break
            if ilk_pts is None:
                ilk_pts = pts
                print(f"DOF tampon {len(ham)} bayt (W*H*4 = {W * H * 4}); ilk PTS {pts / 1e9:.3f} s", flush=True)
            t = time.perf_counter()
            vx, vy, guven = dof_coz(ham, W, H)
            coz_ms.append((time.perf_counter() - t) * 1000)
            onceki = sorted(k for k in gri if k < pts)
            if onceki:
                g0, g1 = gri[onceki[-1]], gri[pts]
                p0 = cv2.goodFeaturesToTrack(g0, 200, 0.01, 7, blockSize=7)
                if p0 is not None:
                    p1, st, _ = cv2.calcOpticalFlowPyrLK(g0, g1, p0, None, **lk)
                    p0r, st2, _ = cv2.calcOpticalFlowPyrLK(g1, g0, p1, None, **lk)
                    iyi = (st.ravel() == 1) & (st2.ravel() == 1) & (np.linalg.norm(p0 - p0r, axis=2).ravel() < 0.5)
                    p0, p1 = p0.reshape(-1, 2)[iyi], p1.reshape(-1, 2)[iyi]
                    d_lk = p1 - p0
                    u1 = np.clip(np.round(p1[:, 0]).astype(int), 0, W - 1)
                    v1 = np.clip(np.round(p1[:, 1]).astype(int), 0, H - 1)
                    if bekleyen is not None:        # önceki kare çiftinin noktaları, bu DOF karesinde
                        bu, bv, satirlar = bekleyen
                        for i, r in enumerate(satirlar):
                            r[6], r[7] = vx[bv[i], bu[i]], vy[bv[i], bu[i]]
                    aralik = (pts - onceki[-1]) / 1e6
                    satirlar = [[guven[v1[i], u1[i]], d_lk[i, 0], d_lk[i, 1], vx[v1[i], u1[i]], vy[v1[i], u1[i]],
                                 aralik, np.nan, np.nan] for i in range(len(d_lk))]
                    kayit += satirlar
                    bekleyen = (u1, v1, satirlar)
                    for adi, yer in (("mevcut", p1), ("onceki", p0)):
                        u = np.clip(np.round(yer[:, 0]).astype(int), 0, W - 1)
                        v = np.clip(np.round(yer[:, 1]).astype(int), 0, H - 1)
                        f = np.c_[vx[v, u], vy[v, u]]
                        hatalar[f"ileri@{adi}" + (" (f = p1-p0)" if adi == "mevcut" else "")] += \
                            list(np.linalg.norm(f - d_lk, axis=1))
                        hatalar[f"geri@{adi}" + (" (f = p0-p1)" if adi == "mevcut" else "")] += \
                            list(np.linalg.norm(f + d_lk, axis=1))
                        if adi == "mevcut":
                            guvenler += list(guven[v, u])
                    if n % 50 == 0:
                        print(f"kare {n}: LK |d| medyan {np.median(np.linalg.norm(d_lk, axis=1)):.2f} px, "
                              f"DOF |f| medyan {np.median(np.hypot(vx, vy)):.2f} px", flush=True)
            for k in [k for k in gri if k < pts]:
                if onceki and k != onceki[-1]:
                    del gri[k]
            onceki_pts = pts
            n += 1
    finally:
        print(f"\n{n} DOF karesi; çözme {np.mean(coz_ms):.2f} ms/kare (Python, {W}x{H})")
        print("LK'ya göre hata (px) — en küçüğü doğru yorum:")
        for k, v in hatalar.items():
            if v:
                v = np.array(v)
                print(f"  {k:28s} medyan {np.median(v):6.2f}  %90 {np.percentile(v, 90):6.2f}  (<1 px: %{100 * np.mean(v < 1):.0f})")
        if guvenler:
            g = np.bincount(np.array(guvenler, int), minlength=16)
            print("LK noktalarında güven dağılımı (0..15):", " ".join(str(x) for x in g))
        if kayit:
            K = np.array(kayit, float)
            gv, dl, f, ar, fg = K[:, 0], K[:, 1:3], K[:, 3:5], K[:, 5], K[:, 6:8]
            print(f"kare aralığı (ms): medyan {np.median(ar):.1f}, en büyük {ar.max():.1f}, "
                  f">1,5×medyan olan çift %{100 * np.mean(ar > 1.5 * np.median(ar)):.0f}")
            tek = ar <= 1.5 * np.median(ar)
            def yaz(ad, hata, m):
                h = hata[m & np.isfinite(hata)]
                if len(h):
                    print(f"  {ad:44s} n={len(h):6d} medyan {np.median(h):6.2f} <1px %{100 * np.mean(h < 1):3.0f}")
            e = np.linalg.norm(f - dl, axis=1)
            print("ardışık çiftler (tek kare aralığı):")
            yaz("f = d (tümü)", e, tek)
            for lo, hi in ((0, 0), (1, 8), (9, 11), (12, 13), (14, 15)):
                yaz(f"f = d, güven {lo}-{hi}", e, tek & (gv >= lo) & (gv <= hi))
            yaz("eksen takası f = (vy, vx)", np.linalg.norm(f[:, ::-1] - dl, axis=1), tek)
            yaz("gecikme: sonraki DOF karesi f = d", np.linalg.norm(fg - dl, axis=1), tek)
            yaz("|d| < 8 px", e, tek & (np.linalg.norm(dl, axis=1) < 8))
            yaz("|d| >= 8 px", e, tek & (np.linalg.norm(dl, axis=1) >= 8))
            m = tek & (gv >= 9)
            if m.any():
                def oran(k):
                    ok = np.abs(dl[m, k]) > 2
                    return float(np.median(f[m, k][ok] / dl[m, k][ok])) if ok.any() else float("nan")
                ox, oy = oran(0), oran(1)
                print(f"  ölçek f/d (|d|>2 px, güven>=9): x {ox:.3f}, y {oy:.3f}")
                print(f"  korelasyon (güven>=9): x {np.corrcoef(f[m, 0], dl[m, 0])[0, 1]:.3f}, "
                      f"y {np.corrcoef(f[m, 1], dl[m, 1])[0, 1]:.3f}")
                print(f"  |d_y| yüzdelikleri LK (50/90/99): {np.percentile(np.abs(dl[m, 1]), [50, 90, 99]).round(2)}; "
                      f"DOF: {np.percentile(np.abs(f[m, 1]), [50, 90, 99]).round(2)}")
        # kapanış: önce EOS (TIOVX/DOF tamponları boşalsın), sonra NULL; bekçi takılırsa yığın döker
        pipe.send_event(Gst.Event.new_eos())
        pipe.get_bus().timed_pop_filtered(3 * Gst.SECOND, Gst.MessageType.EOS | Gst.MessageType.ERROR)
        # Hattı yarıda NULL'a almak TIOVX/DOF'ta takılıyor; süreci os._exit/KILL ile bitirmek ise TIOVX'i kart yeniden
        # başlayana dek kilitliyor ("Unable to init TIOVX module", 8 Ara). Bu yüzden video sonuna (EOS) kadar boşalt, sonra kapat.
        t_k = time.monotonic()
        if a.kapanis == "eos":
            # gst-launch -e'nin yaptığı gibi: EOS'u hatta gönder; appsink'leri çekmeye devam et ki hiçbir dal tıkanmasın
            print("EOS gönderildi, akış boşaltılıyor...", flush=True)
            pipe.send_event(Gst.Event.new_eos())
        else:
            print("hat videonun sonuna kadar boşaltılıyor...", flush=True)
        while not (s_dof.is_eos() and s_gri.is_eos()) and time.monotonic() - t_k < 60:
            s_dof.try_pull_sample(Gst.SECOND // 10)
            s_gri.try_pull_sample(Gst.SECOND // 10)
        m = pipe.get_bus().timed_pop_filtered(5 * Gst.SECOND, Gst.MessageType.EOS | Gst.MessageType.ERROR)
        print(f"boşaltma {time.monotonic() - t_k:.1f} sn, veri yolu: {m.type.first_value_nick if m else 'mesaj yok'}", flush=True)
        pipe.set_state(Gst.State.NULL)
        print("hat kapatıldı", flush=True)
    _ = onceki_pts  # noqa


if __name__ == "__main__":
    main()
