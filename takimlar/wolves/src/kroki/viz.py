"""Görselleştirme: kroki penceresi ve pano (app.py ve araclar/kroki_demo.py ortak)."""
import math

import cv2
import numpy as np

from kroki.geometry import ciz

RENK = np.array([[40, 40, 230], [40, 200, 40]], np.uint8)  # BGR: engel kırmızı, zemin yeşil


def kroki_ciz(kr, sinif, yasak, iz, poz, yol, hedef, boyut=576, gorus_m=10.0):
    """Robot merkezli gorus_m × gorus_m pencere."""
    n = int(round(gorus_m / kr.s))
    r, c, _ = kr.dunyadan(np.array([poz[:2]]))
    r0, c0 = int(r[0]) - n // 2, int(c[0]) - n // 2
    img = np.full((n, n, 3), 128, np.uint8)
    rr0, cc0 = max(r0, 0), max(c0, 0)
    rr1, cc1 = min(r0 + n, kr.n), min(c0 + n, kr.n)
    parca = np.full((rr1 - rr0, cc1 - cc0, 3), 128, np.uint8)
    sn, ys = sinif[rr0:rr1, cc0:cc1], yasak[rr0:rr1, cc0:cc1]
    parca[sn == 0] = (255, 255, 255)
    parca[(sn != 1) & ys] = (190, 190, 255)              # robot yarıçapı kadar şişirilmiş bölge
    parca[sn == 1] = (0, 0, 0)
    img[rr0 - r0:rr1 - r0, cc0 - c0:cc1 - c0] = parca
    k = boyut / n
    img = cv2.resize(img, (boyut, boyut), interpolation=cv2.INTER_NEAREST)

    def px(rc):
        rc = np.asarray(rc, np.float64).reshape(-1, 2)
        return np.c_[(rc[:, 1] - c0 + 0.5) * k, (rc[:, 0] - r0 + 0.5) * k].astype(np.int32)

    if len(iz) > 1:
        ri, ci, _ = kr.dunyadan(np.array(iz)[:, :2])
        cv2.polylines(img, [px(np.c_[ri, ci])], False, (200, 120, 0), 2, cv2.LINE_AA)
    if yol:
        cv2.polylines(img, [px(yol)], False, (0, 170, 0), 3, cv2.LINE_AA)
    if hedef is not None:
        cv2.drawMarker(img, tuple(px([hedef])[0]), (0, 120, 255), cv2.MARKER_STAR, 22, 2)
    p = px(np.c_[r, c])[0]
    uc = (int(p[0] + 18 * math.cos(poz[2])), int(p[1] - 18 * math.sin(poz[2])))
    cv2.arrowedLine(img, tuple(p), uc, (255, 0, 255), 3, cv2.LINE_AA, tipLength=0.4)
    cv2.line(img, (10, boyut - 12), (10 + int(1 / kr.s * k), boyut - 12), (0, 0, 0), 2)
    cv2.putText(img, "1 m", (10, boyut - 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1, cv2.LINE_AA)
    return img


def pano(bgr, maske, yerel, kroki_img, satirlar, egim=None):
    """Sol üst kamera + maske, sol alt anlık kuş bakışı, sağda kroki; üstte metin satırları."""
    H, W = maske.shape
    kam = cv2.addWeighted(bgr, 0.55, RENK[np.minimum(maske, 1)], 0.45, 0)
    if egim is not None:
        cv2.putText(kam, f"egim {egim:+.1f} derece", (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1,
                    cv2.LINE_AA)
    yb = ciz(yerel, olcek=3)
    yb = cv2.resize(yb, (int(yb.shape[1] * H / yb.shape[0]), H), interpolation=cv2.INTER_NEAREST)
    alt = np.full((H, W, 3), 40, np.uint8)
    x0 = max((W - yb.shape[1]) // 2, 0)
    alt[:, x0:x0 + min(yb.shape[1], W)] = yb[:, :W]
    sol = np.vstack([kam, alt])
    if kroki_img.shape[0] != sol.shape[0]:
        kroki_img = cv2.resize(kroki_img, (sol.shape[0], sol.shape[0]), interpolation=cv2.INTER_NEAREST)
    p = np.hstack([sol, kroki_img])
    for i, t in enumerate(satirlar):
        y = 22 + 22 * i
        cv2.putText(p, t, (W + 8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(p, t, (W + 8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
    return p
