"""DMPAC-DOF (tiovxdof) akış görüntüsünü noktalarda çözer.

Piksel biçimi VX_DF_IMAGE_U32 (TI TIOVX tivxDmpacDofNode "32bit encoding format"):
  [3:0] güven 0–15 | [15:4] dikey akış (7 bit işaretli tamsayı + 4 bit kesir) | [31:16] yatay akış (9 bit işaretli + 4 bit kesir)
İkiye tümleyen ve yön kartta doğrulandı (araclar/dof_dogrula.py, 8 Ara 2026): f ≈ (sonraki kare konumu − önceki kare konumu),
LK'ya oran x 0,96 / y 0,92 (fr1_room).
"""
import numpy as np


def noktalarda(akis, uv):
    """akis: (H, W) uint32 DOF karesi; uv: (N, 2) piksel. → (f (N, 2) float32 px, güven (N,) uint8, içeride (N,) bool)."""
    H, W = akis.shape
    u = np.round(uv[:, 0]).astype(np.int64)
    v = np.round(uv[:, 1]).astype(np.int64)
    ic = (u >= 0) & (u < W) & (v >= 0) & (v < H)
    w = np.zeros(len(uv), np.uint32)
    w[ic] = akis[v[ic], u[ic]]
    fx = (w >> 16).astype(np.uint16).view(np.int16).astype(np.float32) / 16.0
    fy = (w & 0xFFF0).astype(np.uint16).view(np.int16).astype(np.float32) / 256.0
    return np.c_[fx, fy], (w & 0xF).astype(np.uint8), ic


def izle(uv, akislar, min_guven=8):
    """Noktaları ardışık DOF kareleriyle ilerletir (her kare: p += f(p)). → (son konumlar, hepsinde geçerli mi)."""
    p = np.asarray(uv, np.float32).copy()
    iyi = np.ones(len(p), bool)
    for akis in akislar:
        f, guven, ic = noktalarda(akis, p)
        iyi &= ic & (guven >= min_guven)
        p += f
    return p, iyi
