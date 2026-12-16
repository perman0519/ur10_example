"""Tabletop objects from the Jetson: /objects/detections (ur10_vision) over foxglove_bridge.

Needs the SSH tunnel to port 8765 and ur10_vision running on the Jetson (see README).
    python mac/object_stream.py        # print what arrives
"""
import json
import math
import struct
import threading
import time

import websocket

from d435i_stream import Cdr

TOPIC = "/objects/detections"
SCHEMA = "ur10_vision/msg/TabletopObjects"
CAMERA_PERIOD_S = 10.0  # /tf also carries the robot links at 125 Hz: look at it only now and then
MAX_LAG_S = 0.7  # drop messages this much later than the fastest one (backlog after a network stall)


def parse(data):
    """CDR TabletopObjects -> (stamp ns, frame, objects). x, y, z in m (z = object top), yaw in rad (long side)."""
    r = Cdr(data)
    stamp, frame = r.header()
    objects = []
    for _ in range(r.get("I")):
        ident = r.get("I")
        pose, size = r.get("d", 7), r.get("d", 3)
        yaw_deg, height, _, _ = r.get("d", 4)
        views = r.get("B")
        gap_mm = r.get("d")
        o = {"id": ident, "x": pose[0], "y": pose[1], "z": height, "yaw": math.radians(yaw_deg),
             "length": size[0], "width": size[1], "views": views, "gap_mm": gap_mm, "observations": r.get("I")}
        if all(math.isfinite(o[k]) for k in ("x", "y", "z", "yaw", "length", "width")):
            objects.append(o)
    return stamp, frame, objects


def camera_position(data):
    r = Cdr(data)
    for _ in range(r.get("I")):
        _, parent = r.header()
        child, v = r.string(), r.get("d", 7)
        if parent == "base" and child == "camera_link":
            return v[:3]
    return None


class ObjectStream:
    def __init__(self, url):
        self.url = url
        self.lock = threading.Lock()
        self.new = None
        self.camera = None  # D435i position in the robot base frame (live calibration)
        self.note = "connecting to " + url
        threading.Thread(target=self.run, daemon=True).start()

    def poll(self):
        """Objects of the newest message, or None if nothing arrived since the last call."""
        with self.lock:
            new, self.new = self.new, None
            return new

    def run(self):
        while True:
            try:
                ws = websocket.create_connection(self.url, timeout=5, subprotocols=["foxglove.sdk.v1"])
                try:
                    self.receive(ws)
                finally:
                    ws.close()
            except (OSError, ValueError, struct.error, websocket.WebSocketException) as e:
                self.note = f"{TOPIC}: {e}"
                time.sleep(1)

    def receive(self, ws):
        self.note = f"{TOPIC} not advertised (ur10_vision running?)"
        channel, fastest, sub, object_sub, tf_sub = None, None, 0, None, None
        tf_channel, camera_t = None, 0.0
        while True:
            pkt = ws.recv()
            if not pkt:
                raise websocket.WebSocketConnectionClosedException("connection closed")
            if tf_channel is not None and tf_sub is None and time.time() - camera_t > CAMERA_PERIOD_S:
                sub += 1
                tf_sub = sub
                ws.send(json.dumps({"op": "subscribe", "subscriptions": [{"id": sub, "channelId": tf_channel}]}))
            if isinstance(pkt, str):
                msg = json.loads(pkt)
                if msg["op"] == "unadvertise" and channel in msg["channelIds"]:
                    channel, self.note = None, f"{TOPIC} stopped"
                for ch in msg["channels"] if msg["op"] == "advertise" else []:
                    if ch["topic"] == TOPIC and ch["encoding"] == "cdr" and ch["schemaName"] == SCHEMA:
                        channel, sub, fastest = ch["id"], sub + 1, None
                        object_sub = sub
                        ws.send(json.dumps({"op": "subscribe", "subscriptions": [{"id": sub, "channelId": channel}]}))
                        self.note = f"waiting for {TOPIC} (calibration valid?)"
                    elif ch["topic"] == "/tf" and ch["encoding"] == "cdr":
                        tf_channel, tf_sub = ch["id"], None
            elif pkt[0] == 1 and struct.unpack_from("<I", pkt, 1)[0] == tf_sub:
                camera = camera_position(pkt[13:])
                if camera:
                    self.camera, camera_t = camera, time.time()
                    ws.send(json.dumps({"op": "unsubscribe", "subscriptionIds": [tf_sub]}))
                    tf_sub = None
            elif pkt[0] == 1 and struct.unpack_from("<I", pkt, 1)[0] == object_sub:
                stamp, frame, objects = parse(pkt[13:])
                if frame != "base":
                    raise ValueError(f'frame "{frame}", expected "base"')
                lag = time.time() - stamp * 1e-9  # includes the Jetson/Mac clock offset
                fastest = lag if fastest is None else min(fastest, lag)
                if lag - fastest > MAX_LAG_S:
                    self.note = "detections arrive late"
                    continue
                with self.lock:
                    self.new, self.note = objects, "no new messages, calibration valid?"


if __name__ == "__main__":
    stream = ObjectStream("ws://127.0.0.1:8765")
    while True:
        time.sleep(0.5)
        found = stream.poll()
        print(stream.note if found is None else
              "  ".join(f"#{o['id']} ({o['x'] * 1000:.0f}, {o['y'] * 1000:.0f}) mm, "
                        f"{o['length'] * 1000:.0f}x{o['width'] * 1000:.0f}x{o['z'] * 1000:.0f}, "
                        f"{math.degrees(o['yaw']):.0f} deg, {o['views']} cam" for o in found) or "no objects", flush=True)
