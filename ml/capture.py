"""Record training data from a node running the recorder firmware (README, "Train on your own movements").

    python capture.py normal --seconds 120     # node at rest, humming, being carried gently ...
    python capture.py sudden --clips 30        # make ONE abrupt movement after each "NOW"
"""
import argparse
import queue
import time
from pathlib import Path

import numpy as np
import paho.mqtt.client as mqtt

FS = 100
CLIP = 3 * FS


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("label", choices=["normal", "sudden"])
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--base", default="sensors")
    ap.add_argument("--seconds", type=int, default=60)
    ap.add_argument("--clips", type=int, default=20)
    ap.add_argument("--out", default=Path(__file__).parent / "data", type=Path)
    a = ap.parse_args()

    q = queue.Queue()
    c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    c.on_connect = lambda cl, *_: cl.subscribe(f"{a.base}/raw")
    c.on_message = lambda _c, _u, m: q.put(m.payload.decode())
    c.connect(a.host, a.port)
    c.loop_start()

    def read(n):
        rows = []
        while len(rows) < n:
            try:
                msg = q.get(timeout=5)
            except queue.Empty:
                raise SystemExit(f"no data on {a.base}/raw: is the recorder firmware running and connected?")
            rows += [[float(v) for v in line.split(",")] for line in msg.split()]
        return rows[:n]

    def flush():
        while not q.empty():
            q.get_nowait()

    read(1)
    clips = a.clips if a.label == "sudden" else max(1, a.seconds * FS // CLIP)
    print(f"recording {clips} clips of {CLIP // FS} s")
    data = []
    if a.label == "normal":
        flush()
    for i in range(clips):
        if a.label == "sudden":
            print(f"{i + 1}/{clips}  hold still ...", end="", flush=True)
            time.sleep(1.5)
            flush()
            head = read(FS)
            print("  NOW!", flush=True)
            rows = head + read(CLIP - FS)
        else:
            rows = read(CLIP)
        data += [[i, *r] for r in rows]

    a.out.mkdir(exist_ok=True)
    f = a.out / f"{a.label}_{time.strftime('%Y%m%d_%H%M%S')}.csv"
    np.savetxt(f, data, delimiter=",", fmt="%g", header="clip,ax,ay,az,gx,gy,gz", comments="")
    print(f"saved {f}")


if __name__ == "__main__":
    main()
