import numpy as np
def ornek(rng):
    # gerçekçi: ileri hareket + sapma; zemin akışı + gürültü, %30 piksel engel (farklı akış)
    a = np.array([rng.normal(0, 2), rng.normal(0, 1), rng.normal(0, 1), rng.normal(3, 2), rng.normal(0, 1), rng.normal(6, 3), rng.normal(0, 1), rng.normal(4, 2)], np.float32)
    B = np.load(__import__("os").path.join(__import__("os").path.dirname(__import__("os").path.abspath(__file__)), "B.npy"))[0]; pred = np.stack([np.tensordot(a, B[:8], 1), np.tensordot(a, B[8:], 1)])
    F = pred + rng.normal(0, 0.5, pred.shape)
    m = rng.random(pred.shape[1:]) < 0.3; F[:, m] = F[:, m] * rng.uniform(0.2, 0.6) + rng.normal(0, 1, (2, m.sum()))
    return F[None].astype(np.float32), a.reshape(1, 8, 1, 1)
