"""Window features. firmware/core/src/features.c computes exactly the same; change both together."""
import numpy as np

WINDOW = 50   # 0.5 s at 100 Hz
HOP = 10      # one decision every 0.1 s
NAMES = ["acc_std", "acc_mag_range", "acc_step_max", "acc_step_mean",
         "gyro_std", "gyro_dev_max", "gyro_step_max", "gyro_step_mean"]


def features(w):
    """w: (..., WINDOW, 6) -> (..., 8). Independent of mounting direction and of gyro offset."""
    a, g = w[..., :3].astype(np.float64), w[..., 3:].astype(np.float64)
    mag = np.linalg.norm(a, axis=-1)
    da = np.linalg.norm(np.diff(a, axis=-2), axis=-1)
    dg = np.linalg.norm(np.diff(g, axis=-2), axis=-1)
    gc = g - g.mean(-2, keepdims=True)
    f = np.stack([
        np.sqrt(a.var(-2).sum(-1)), mag.max(-1) - mag.min(-1), da.max(-1), da.mean(-1),
        np.sqrt(g.var(-2).sum(-1)), np.linalg.norm(gc, axis=-1).max(-1), dg.max(-1), dg.mean(-1),
    ], -1)
    return np.log(f + 1e-3)


def windows(x, hop=HOP):
    starts = np.arange(0, len(x) - WINDOW + 1, hop)
    return starts, x[starts[:, None] + np.arange(WINDOW)]
