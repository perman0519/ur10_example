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
LABELS, STRING = "/objects/labels", "std_msgs/msg/String"  # ros/object_classifier.py
LABELS_LIVE_S = 3.0
DEPTH_LIVE_S = 2.0
SAME_OBJECT = 0.05  # m between the two cameras' centres of one object
D435I, C920 = CAMERAS = ("camera_link", "c920_optical_frame")
JUDGED_LOOKS = 5  # after this many looks "no name" means: not a known class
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


def near(a, b):
    return math.hypot(a["x"] - b["x"], a["y"] - b["y"]) < SAME_OBJECT


def camera_positions(data):
    r, out = Cdr(data), {}
    for _ in range(r.get("I")):
        _, parent = r.header()
        child, v = r.string(), r.get("d", 7)
        if parent == "base" and child in CAMERAS:
            out[child] = v[:3]
    return out


class ObjectStream:
    def __init__(self, url):
        self.url = url
        self.lock = threading.Lock()
        self.new, self.depth_t = None, 0.0
        self.labels, self.webcam, self.labels_t = {}, [], 0.0
        self.cameras = {}  # child frame -> position in the robot base frame (live calibration)
        self.note = "connecting to " + url
        threading.Thread(target=self.run, daemon=True).start()

    def poll(self):
        """Objects of the newest message, or None if nothing arrived since the last call.
        "name" / "conf": class from the classifier (None = not known yet), "judged": that answer is final.
        "webcam": the same object as YOLO outlines it in one camera ("camera"). Objects without depth ("depth": False)
        come only from there."""
        with self.lock:
            new, self.new = self.new, None
            labels, webcam = (self.labels, self.webcam) if self.labelled() else ({}, [])
        for o in new or []:
            label = labels.get(o["id"], {})
            o["name"], o["conf"] = label.get("name"), label.get("conf", 0.0)
            o["judged"] = o["name"] is not None or label.get("looks", 0) >= JUDGED_LOOKS
            o.update(depth=True, webcam=None, outlines=[])
        if new is not None:
            for w in sorted(webcam, key=lambda w: -w["conf"]):
                # Keep both views until the arm occlusion check in ObjectMemory.
                obj = next((o for o in new if o["depth"] and o["id"] == w["match"] and near(w, o)), None)
                if obj is None:
                    obj = next((o for o in new if near(w, o)), None)
                if obj is None:
                    obj = {**w, "judged": True, "depth": False, "webcam": w, "outlines": [],
                           "views": 1, "gap_mm": 0.0, "observations": 0}
                    new.append(obj)
                obj["outlines"].append(w)
                if obj["webcam"] is None:
                    obj["webcam"] = w
        return new

    def depth_live(self):
        """The D435i delivers objects (or an empty table)."""
        return time.time() - self.depth_t < DEPTH_LIVE_S

    def labelled(self):
        """The classifier is running."""
        return time.time() - self.labels_t < LABELS_LIVE_S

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
        channel, fastest, sub, object_sub, tf_sub, label_sub = None, None, 0, None, None, None
        tf_channel, camera_t, asked, cameras = None, 0.0, 0.0, {}
        while True:
            pkt = ws.recv()
            if not pkt:
                raise websocket.WebSocketConnectionClosedException("connection closed")
            if tf_channel is not None and tf_sub is None and time.time() - camera_t > CAMERA_PERIOD_S:
                sub += 1
                tf_sub, asked = sub, time.time()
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
                    elif ch["topic"] == LABELS and ch["encoding"] == "cdr" and ch["schemaName"] == STRING:
                        sub += 1
                        label_sub = sub
                        ws.send(json.dumps({"op": "subscribe", "subscriptions": [{"id": sub, "channelId": ch["id"]}]}))
                    elif ch["topic"] == "/tf" and ch["encoding"] == "cdr":
                        tf_channel, tf_sub = ch["id"], None
            elif pkt[0] == 1 and struct.unpack_from("<I", pkt, 1)[0] == tf_sub:
                cameras.update(camera_positions(pkt[13:]))
                if len(cameras) == len(CAMERAS) or cameras and time.time() - asked > 1.0:
                    self.cameras, cameras, camera_t = cameras, {}, time.time()
                    ws.send(json.dumps({"op": "unsubscribe", "subscriptionIds": [tf_sub]}))
                    tf_sub = None
            elif pkt[0] == 1 and struct.unpack_from("<I", pkt, 1)[0] == label_sub:
                packet = json.loads(Cdr(pkt[13:]).string())
                with self.lock:
                    self.labels = {o["id"]: o for o in packet["objects"]}
                    self.webcam, self.labels_t = packet.get("webcam", []), time.time()
                    if not self.depth_live():  # D435i down or not calibrated: go on with the C920 alone
                        self.new, self.note = [], "only the C920"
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
                    self.new, self.depth_t, self.note = objects, time.time(), "no new messages, calibration valid?"


if __name__ == "__main__":
    stream = ObjectStream("ws://127.0.0.1:8765")
    while True:
        time.sleep(0.5)
        found = stream.poll()
        print(stream.note if found is None else
              "  ".join(f"#{o['id']} {o['name'] or '?'} {o['conf']:.2f} ({o['x'] * 1000:.0f}, {o['y'] * 1000:.0f}) mm, "
                        f"{o['length'] * 1000:.0f}x{o['width'] * 1000:.0f}x{o['z'] * 1000:.0f}, "
                        f"{math.degrees(o['yaw']):.0f} deg, {o['views']} cam" for o in found) or "no objects", flush=True)
