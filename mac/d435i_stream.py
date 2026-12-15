"""D435i colour + aligned depth + live calibration from the Jetson (foxglove_bridge) -> latest matched frame.

Needs the SSH tunnel to port 8765 and ur10_vision running on the Jetson (see README).
"""
import json
import struct
import threading
import time
from collections import OrderedDict

import cv2
import numpy as np
import websocket

CAM = "/camera/camera/"
COLOR = CAM + "color/image_raw/compressed"
DEPTH = CAM + "aligned_depth_to_color/image_raw/compressedDepth"
INFO = CAM + "color/camera_info"
VALID = "/calibration/d435i/valid"
TOPICS = {COLOR, DEPTH, INFO, VALID, "/tf", "/tf_static"}
STALE_S = 1.0


class Cdr:
    def __init__(self, data):
        self.b, self.i = data[4:], 0
        self.e = "<" if data[1] & 1 else ">"

    def get(self, fmt, n=1):
        size = struct.calcsize(fmt)
        self.i += -self.i % size
        out = struct.unpack_from(f"{self.e}{n}{fmt}", self.b, self.i)
        self.i += size * n
        return out if n > 1 else out[0]

    def bytes(self):
        n = self.get("I")
        self.i += n
        return self.b[self.i - n:self.i]

    def string(self):
        return self.bytes().rstrip(b"\0").decode()

    def header(self):
        sec, nsec = self.get("i"), self.get("I")
        return sec * 10**9 + nsec, self.string()


def transform(v):
    x, y, z, w = v[3:]
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    T[:3, 3] = v[:3]
    return T


class D435i:
    def __init__(self, url):
        self.url = url
        self.cond = threading.Condition()
        self.reset()
        threading.Thread(target=self.run, daemon=True).start()

    def reset(self):
        self.color, self.depth = OrderedDict(), OrderedDict()
        self.tf, self.info = {}, None
        self.valid, self.valid_t, self.tf_t = False, 0.0, 0.0
        self.pair, self.note = None, "connecting to " + self.url

    def run(self):
        while True:
            try:
                ws = websocket.create_connection(self.url, timeout=5, subprotocols=["foxglove.sdk.v1"])
                try:
                    self.receive(ws)
                finally:
                    ws.close()
            except (OSError, websocket.WebSocketException) as e:
                with self.cond:
                    self.reset()
                    self.note = f"{self.url}: {e}"
                time.sleep(1)

    def receive(self, ws):
        subs = {}
        while True:
            pkt = ws.recv()
            if not pkt:
                raise websocket.WebSocketConnectionClosedException("connection closed")
            if isinstance(pkt, str):
                msg = json.loads(pkt)
                if msg["op"] == "advertise":
                    new = []
                    for ch in msg["channels"]:
                        if ch["topic"] in TOPICS and ch["encoding"] == "cdr":
                            new.append({"id": len(subs) + 1, "channelId": ch["id"]})
                            subs[len(subs) + 1] = ch["topic"]
                    if new:
                        ws.send(json.dumps({"op": "subscribe", "subscriptions": new}))
            elif pkt[0] == 1:
                with self.cond:
                    self.store(subs[struct.unpack_from("<I", pkt, 1)[0]], Cdr(pkt[13:]))

    def store(self, topic, r):
        now = time.monotonic()
        if topic == VALID:
            self.valid, self.valid_t = bool(r.get("B")), now
        elif topic in ("/tf", "/tf_static"):
            for _ in range(r.get("I")):
                _, parent = r.header()
                child = r.string()
                self.tf[child] = parent, transform(r.get("d", 7))
                if parent == "base" and child == "camera_link":
                    self.tf_t = now
        elif topic == INFO:
            r.header()
            size = r.get("I"), r.get("I")
            r.string()
            n = r.get("I")
            D = np.array([r.get("d") for _ in range(n)])
            self.info = size, np.array(r.get("d", 9)).reshape(3, 3), D
        else:
            stamp, frame = r.header()
            r.string()
            mine, other = (self.color, self.depth) if topic == COLOR else (self.depth, self.color)
            mine[stamp] = r.bytes(), frame
            while len(mine) > 15:
                mine.popitem(last=False)
            if stamp in other and (self.pair is None or stamp > self.pair[0]):
                self.pair = stamp, self.color[stamp][0], self.depth[stamp][0], frame, now
                self.cond.notify_all()

    def base_T(self, frame):
        T = np.eye(4)
        for _ in range(10):
            if frame == "base":
                return T
            if frame not in self.tf:
                return None
            frame, step = self.tf[frame]
            T = step @ T
        return None

    def read(self, last=None, timeout=1.0):
        """Next frame newer than stamp `last`: (dict, "") or (None, reason)."""
        with self.cond:
            self.cond.wait_for(lambda: self.pair is not None and self.pair[0] != last, timeout)
            now = time.monotonic()
            if self.pair is None or self.pair[0] == last or now - self.pair[4] > STALE_S:
                return None, self.note if self.pair is None else "no new D435i frames"
            if not self.valid or now - self.valid_t > STALE_S:
                self.cond.wait(0.1)
                return None, "D435i calibration not valid (/calibration/d435i/valid)"
            stamp, color, depth, frame, _ = self.pair
            T = self.base_T(frame)
            if T is None or now - self.tf_t > STALE_S or self.info is None:
                self.cond.wait(0.1)
                return None, "no live TF base -> camera or no camera_info"
            size, K, D = self.info
        bgr = cv2.imdecode(np.frombuffer(color, np.uint8), cv2.IMREAD_COLOR)
        mm = cv2.imdecode(np.frombuffer(depth[12:], np.uint8), cv2.IMREAD_UNCHANGED)
        if bgr is None or mm is None or bgr.shape[:2] != size or mm.shape != size:
            return None, "bad image"
        return {"stamp": stamp, "bgr": bgr, "depth": mm / 1000.0, "K": K, "D": D, "T": T}, ""


def surface_points(f, mask):
    """Robot-frame points (N,3) of the mask pixels, depth outliers (background at the edge) removed."""
    v, u = np.nonzero((mask > 0) & (f["depth"] > 0))
    if len(u) < 30:
        return np.empty((0, 3))
    z = f["depth"][v, u]
    keep = np.abs(z - np.median(z)) < 0.15
    u, v, z = u[keep], v[keep], z[keep]
    xy = cv2.undistortPoints(np.stack([u, v], 1).astype(float)[:, None], f["K"], f["D"])[:, 0]
    cam = np.column_stack([xy * z[:, None], z])
    return cam @ f["T"][:3, :3].T + f["T"][:3, 3]
