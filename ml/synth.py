"""Synthetic 6-axis IMU clips, used until you have recordings from your own node.

Every clip is (N, 6): ax, ay, az in g and gx, gy, gz in deg/s, at 100 Hz.
"""
import numpy as np

FS = 100


def _unit(rng):
    v = rng.normal(size=3)
    return v / np.linalg.norm(v)


def _loguni(rng, lo, hi):
    return float(np.exp(rng.uniform(np.log(lo), np.log(hi))))


def _smooth(x, n):
    k = np.hanning(n + 2)[1:-1]
    k /= k.sum()
    return np.stack([np.convolve(np.pad(c, n, mode="edge"), k, "same")[n:-n] for c in x.T], 1)


def _rotate_gravity(g0, gyro_dps):
    """Gravity as seen by the sensor while the node turns at gyro_dps."""
    out = np.empty((len(gyro_dps), 3))
    g = g0.copy()
    for i, w in enumerate(np.deg2rad(gyro_dps) / FS):
        g = g - np.cross(w, g)
        g /= np.linalg.norm(g)
        out[i] = g
    return out


def normal(rng, n=300):
    """Things that must NOT raise an alert: still, vibrating, slowly tilted or carried."""
    t = np.arange(n) / FS
    lin = np.zeros((n, 3))
    gyro = np.zeros((n, 3))
    kind = rng.choice(["still", "vibration", "tilt", "carry"])
    if kind == "vibration":
        for _ in range(rng.integers(1, 4)):
            lin += np.outer(_loguni(rng, 0.005, 0.06)
                            * np.sin(2 * np.pi * rng.uniform(8, 48) * t + rng.uniform(0, 6.3)), _unit(rng))
    if kind in ("tilt", "carry"):
        w = _smooth(rng.normal(size=(n, 3)), 80)
        gyro += w / (np.abs(w).max() + 1e-9) * _loguni(rng, 3, 60)
    if kind == "carry":
        f = rng.uniform(0.8, 2.0)
        lin += np.outer(rng.uniform(0.02, 0.12) * np.sin(2 * np.pi * f * t), _unit(rng))
    return _finish(rng, lin, gyro)


def sudden(rng, n=300):
    """Something normal, plus one abrupt movement somewhere in the middle."""
    base = normal_parts(rng, n)
    lin, gyro = base
    t = np.arange(n) / FS
    t0 = rng.uniform(0.8, n / FS - 0.9)
    kind = rng.choice(["knock", "jerk", "shake", "twist", "drop"])
    d, d2 = _unit(rng), _unit(rng)
    dt = t - t0
    on = dt >= 0
    if kind == "knock":                       # short hit with a decaying ring
        a = _loguni(rng, 0.4, 5) * np.exp(-dt / rng.uniform(0.015, 0.06)) * np.cos(2 * np.pi * rng.uniform(8, 35) * dt)
        lin += np.outer(np.where(on, a, 0), d)
        w = _loguni(rng, 10, 150) * np.exp(-dt / 0.06) * np.sin(2 * np.pi * rng.uniform(5, 15) * dt)
        gyro += np.outer(np.where(on, w, 0), d2)
    elif kind == "jerk":                      # snatched up / shoved: accelerate then brake
        T = rng.uniform(0.12, 0.4)
        s = np.where(on & (dt < T), np.sin(2 * np.pi * dt / T), 0)
        lin += np.outer(_loguni(rng, 0.4, 3) * s, d)
        gyro += np.outer(_loguni(rng, 30, 300) * np.abs(s), d2)
    elif kind == "shake":
        T = rng.uniform(0.4, 0.9)
        s = np.where(on & (dt < T), np.sin(2 * np.pi * rng.uniform(3, 9) * dt), 0)
        lin += np.outer(_loguni(rng, 0.4, 3) * s, d)
        gyro += np.outer(_loguni(rng, 30, 300) * s, d2)
    elif kind == "twist":
        T = rng.uniform(0.12, 0.4)
        s = np.where(on & (dt < T), np.sin(np.pi * dt / T) ** 2, 0)
        gyro += np.outer(_loguni(rng, 150, 500) * s, d2)
        lin += np.outer(_loguni(rng, 0.1, 0.6) * s, d)
    else:                                     # drop: brief free fall, then impact
        T = rng.uniform(0.12, 0.3)
        imp = _loguni(rng, 1.5, 7) * np.exp(-(dt - T) / 0.03) * np.cos(2 * np.pi * 20 * (dt - T))
        lin += np.outer(np.where(dt >= T, imp, 0), d)
        x = _finish(rng, lin, gyro, freefall=on & (dt < T))
        return x
    return _finish(rng, lin, gyro)


def normal_parts(rng, n):
    t = np.arange(n) / FS
    lin = np.outer(rng.choice([0, _loguni(rng, 0.003, 0.03)]) * np.sin(2 * np.pi * rng.uniform(8, 45) * t), _unit(rng))
    w = _smooth(rng.normal(size=(n, 3)), 80)
    gyro = w / (np.abs(w).max() + 1e-9) * rng.choice([0, _loguni(rng, 2, 30)])
    return lin, gyro


def _finish(rng, lin, gyro, freefall=None):
    g = _rotate_gravity(_unit(rng), gyro)
    if freefall is not None:
        g = np.where(freefall[:, None], 0.0, g)
    n = len(lin)
    acc = np.clip(g + lin + rng.normal(0, _loguni(rng, 0.0008, 0.008), (n, 3)), -8, 8)
    bias = rng.uniform(-1, 1, 3) * _loguni(rng, 0.3, 20)   # cheap gyros are far from zero at rest
    gy = np.clip(gyro + bias + rng.normal(0, _loguni(rng, 0.03, 0.4), (n, 3)), -1000, 1000)
    return np.hstack([acc, gy]).astype(np.float32)
