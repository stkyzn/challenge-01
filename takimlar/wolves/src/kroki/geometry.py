"""Kuş bakışı izdüşüm (IPM) ve engel ayak izi (docs/KROKI_TALIMATLAR.md bölüm 5).

Dünya W: zemin üzerinde, kameranın altında; x ileri, y sola, z yukarı. Kamera merkezi C = (0, 0, h).
Kamera (OpenCV): x sağ, y aşağı, z ileri. g: kamera çerçevesinde birim aşağı vektörü (attitude.Tutum).
  z_w = -g, x_w = kameranın ileri ekseninin zemine izdüşümü, y_w = z_w × x_w
  R_wc satırları (x_w, y_w, z_w) kamera koordinatında: p_w = R_wc p_c
  Zemin noktası (x, y, 0): p ~ K R_wc^T M (x, y, 1)^T, M = diag(1, 1, -h)  →  H = K R_wc^T M

Grid: hücre s (m); satır 0 = en uzak (x = ileri_max), sütun 0 = en sol (y = +yan).
Hücre kodları: 0 bilinmiyor, 1 boş (zemin), 2 dolu (engelin zemine değdiği yer).
Düz zemin varsayımı yalnızca zemin pikselleri için doğru; engelin yalnızca alt kenarı (ayak izi) yansıtılır.
"""
import numpy as np
import cv2

BILINMIYOR, BOS, DOLU = 0, 1, 2


def K_olcekle(K, kaynak_wh, hedef_wh):
    """Kırpmadan yeniden boyutlandırılmış görüntü için iç parametreler (piksel merkezi kuralıyla)."""
    sx, sy = hedef_wh[0] / kaynak_wh[0], hedef_wh[1] / kaynak_wh[1]
    K = np.asarray(K, np.float64)
    return np.array([[K[0, 0] * sx, 0, (K[0, 2] + 0.5) * sx - 0.5],
                     [0, K[1, 1] * sy, (K[1, 2] + 0.5) * sy - 0.5],
                     [0, 0, 1]])


def R_dunya_kamera(g):
    """g (kamera çerçevesinde aşağı) → R_wc (p_w = R_wc p_c)."""
    z = -np.asarray(g, np.float64)
    z /= np.linalg.norm(z)
    ileri = np.array([0.0, 0.0, 1.0])
    x = ileri - ileri.dot(z) * z
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return np.stack([x, y, z])


class KusBakisi:
    def __init__(self, K, h, ileri=(0.3, 5.0), yan=3.0, hucre=0.05):
        self.K = np.asarray(K, np.float64)
        self.Kinv = np.linalg.inv(self.K)
        self.h, self.s = float(h), float(hucre)
        self.xmin, self.xmax, self.ymax = ileri[0], ileri[1], yan
        self.boy = (int(round((ileri[1] - ileri[0]) / hucre)), int(round(2 * yan / hucre)))  # (satır, sütun)
        # (x, y, 1) metre → (sütun, satır, 1) hücre (merkezler)
        self.S = np.array([[0, -1 / hucre, yan / hucre - 0.5],
                           [-1 / hucre, 0, ileri[1] / hucre - 0.5],
                           [0, 0, 1]])

    def H_zemin(self, g):
        """Zemin (x, y, 1) → görüntü pikseli homografisi."""
        return self.K @ R_dunya_kamera(g).T @ np.diag([1.0, 1.0, -self.h])

    def zemine(self, g, uv):
        """Pikseller (N, 2) → zemin (N, 2) metre; ışını zemini kesmeyenler NaN."""
        uv = np.asarray(uv, np.float64).reshape(-1, 2)
        d = R_dunya_kamera(g) @ (self.Kinv @ np.c_[uv, np.ones(len(uv))].T)  # (3, N) dünya yönleri
        with np.errstate(divide="ignore", invalid="ignore"):
            t = np.where(d[2] < -1e-6, self.h / -d[2], np.nan)
        return (d[:2] * t).T

    def hucreye(self, xy):
        """Zemin (N, 2) metre → (satır, sütun) tamsayı; grid dışı/NaN atılır."""
        xy = np.asarray(xy, np.float64)
        xy = xy[np.isfinite(xy).all(1)]
        sut = np.floor((self.ymax - xy[:, 1]) / self.s).astype(int)
        sat = np.floor((self.xmax - xy[:, 0]) / self.s).astype(int)
        ok = (sat >= 0) & (sat < self.boy[0]) & (sut >= 0) & (sut < self.boy[1])
        return sat[ok], sut[ok]

    def ayak_izi(self, mask, min_engel=3):
        """Her sütunda alttan yukarı: zeminden engele ilk geçiş pikseli (u, v).
        Alt satır zaten engelse temas noktası en alt satır kabul edilir (temkinli: olduğundan yakın).
        min_engel: geçişin üstünde en az bu kadar ardışık engel pikseli olmalı (gürültü süzgeci)."""
        H = mask.shape[0]
        engel = mask == 0
        # aşağıdan yukarı ardışık engel sayısı yerine basit kontrol: v, v-1, ..., v-min_engel+1 engel
        tut = engel.copy()
        for k in range(1, min_engel):
            tut[k:] &= engel[:-k]
        tut[:min_engel - 1] = False
        gecis = np.zeros_like(engel)
        gecis[:-1] = tut[:-1] & (mask[1:] == 1)          # altı zemin, kendisi (ve üstü) engel
        gecis[-1] = tut[-1]                              # alt satır engel
        # her sütunda en alttaki geçiş
        satir = np.where(gecis.any(0), H - 1 - np.argmax(gecis[::-1], axis=0), -1)
        u = np.nonzero(satir >= 0)[0]
        return np.c_[u + 0.5, satir[u] + 1.0]            # pikselin alt kenarı = zemine değdiği yer

    def izdusum(self, mask, g):
        """mask (H, W): 1 zemin, 0 engel (255 yok say) → grid (satır, sütun) uint8: 0/1/2."""
        Hg = self.S @ np.linalg.inv(self.H_zemin(g))     # görüntü → grid
        boyut = (self.boy[1], self.boy[0])
        zemin = cv2.warpPerspective((mask == 1).astype(np.uint8), Hg, boyut, flags=cv2.INTER_NEAREST,
                                    borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        grid = np.where(zemin > 0, BOS, BILINMIYOR).astype(np.uint8)
        # ufkun üstündeki pikseller homografide zeminin "arkasına" katlanır: kamera önünde mi diye bak
        sat, sut = np.mgrid[0:self.boy[0], 0:self.boy[1]]
        x = self.xmax - (sat + 0.5) * self.s
        y = self.ymax - (sut + 0.5) * self.s
        p = self.H_zemin(g) @ np.stack([x.ravel(), y.ravel(), np.ones(x.size)])
        grid[(p[2] <= 0).reshape(grid.shape)] = BILINMIYOR
        uv = self.ayak_izi(mask)
        if len(uv):
            r, c = self.hucreye(self.zemine(g, uv))
            grid[r, c] = DOLU
        return grid


def ciz(grid, olcek=4, s=0.05, xmax=5.0):
    """Grid → BGR görüntü: gri bilinmiyor, beyaz boş, siyah dolu; 1 m halkaları, robot altta ortada."""
    renk = np.array([[128, 128, 128], [255, 255, 255], [0, 0, 0]], np.uint8)
    img = cv2.resize(renk[grid], None, fx=olcek, fy=olcek, interpolation=cv2.INTER_NEAREST)
    w = img.shape[1]
    robot = (w // 2, int(round(xmax / s * olcek)))      # x = 0 noktası (grid'in biraz altında)
    for m in range(1, int(xmax) + 1):
        cv2.circle(img, robot, int(m / s * olcek), (200, 150, 0), 1, cv2.LINE_AA)
        cv2.putText(img, f"{m} m", (robot[0] + 4, robot[1] - int(m / s * olcek) + 14),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (200, 150, 0), 1, cv2.LINE_AA)
    return img
