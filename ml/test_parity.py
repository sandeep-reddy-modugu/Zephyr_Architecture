"""Check that the C features and model give the same answers as Python. Needs a C compiler (gcc or clang)."""
import ctypes
import re
import subprocess
import tempfile
from pathlib import Path

import numpy as np

import synth
from features import WINDOW, features, windows

CORE = Path(__file__).parent.parent / "firmware/core"
hdr = (CORE / "src/model_weights.h").read_text()


def arr(name):
    m = re.search(rf"float {name}((?:\[\d+\])*) = (.*?);", hdr, re.S)
    v = np.array([float(x) for x in re.findall(r"-?\d[\d.]*e[+-]\d+", m[2])])
    return v.reshape([int(d) for d in re.findall(r"\d+", m[1])] or [1])


def py_model(f):
    x = (f - arr("model_mean")) / arr("model_std")
    x = np.maximum(x @ arr("model_w1").T + arr("model_b1"), 0)
    x = np.maximum(x @ arr("model_w2").T + arr("model_b2"), 0)
    return 1 / (1 + np.exp(-(x @ arr("model_w3") + arr("model_b3")[0])))


with tempfile.TemporaryDirectory() as t:
    so = f"{t}/core.so"
    subprocess.run(["cc", "-O2", "-shared", "-fPIC", f"-I{CORE}/include", "-o", so,
                    *[str(p) for p in (CORE / "src").glob("*.c")], "-lm"], check=True)
    lib = ctypes.CDLL(so)
    lib.model_run.restype = ctypes.c_float
    F8 = ctypes.c_float * 8
    rng = np.random.default_rng(5)
    ef = ep = 0
    for i in range(200):
        clip = (synth.sudden if i % 2 else synth.normal)(rng)
        _, ws = windows(clip)
        want_f = features(ws)
        want_p = py_model(want_f)
        for w, wf, wp in zip(ws, want_f, want_p):
            shift = int(rng.integers(WINDOW))            # the C side reads a ring buffer
            buf = np.ascontiguousarray(np.roll(w, shift, 0), np.float32)
            out = F8()
            lib.features_compute(buf.ctypes.data_as(ctypes.c_void_p), shift, out)
            ef = max(ef, np.abs(np.array(out) - wf).max())
            ep = max(ep, abs(lib.model_run(out) - wp))
print(f"largest difference: features {ef:.1e}, probability {ep:.1e}")
assert ef < 5e-3 and ep < 5e-3, "C and Python disagree"
print("OK")
