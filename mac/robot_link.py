"""Robot state and commands through the Jetson: foxglove_bridge (SSH tunnel, port 8765) <-> ros/ur_udp_bridge.py

    python mac/robot_link.py        # print what arrives (sends nothing)
"""
import itertools
import json
import struct
import threading
import time

import websocket

from d435i_stream import Cdr

URL = "ws://127.0.0.1:8765"
STATE, COMMAND = "/mujoco/state", "/mujoco/command"
STRING = "std_msgs/msg/String"
STOP_RETRY_S = 0.3


def cdr_string(text):
    data = text.encode() + b"\0"
    return b"\x00\x01\x00\x00" + struct.pack("<I", len(data)) + data


class RobotLink:
    def __init__(self, url=URL):
        self.url = url
        self.lock = threading.Lock()
        self.ws = None
        self.q, self.status = None, None  # newest messages not yet returned by poll()
        self.seen = None  # newest Jetson time received
        self.ids = itertools.count(int(time.time() * 1000))
        self.stop_id, self.stop_t, self.stop_t0 = None, 0.0, 0.0  # stop command not confirmed yet
        self.note = "connecting to " + url
        threading.Thread(target=self.run, daemon=True).start()

    def poll(self):
        """(joint angles or None, status or None) received since the last call. Repeats an unconfirmed stop."""
        with self.lock:
            q, status, self.q, self.status = self.q, self.status, None, None
        if status is not None and self.stop_id is not None and (status.get("last_id") or 0) >= self.stop_id:
            self.stop_id = None
        if self.stop_id is not None and time.time() - self.stop_t > STOP_RETRY_S:
            self.stop_t = time.time()
            self.transmit({"cmd": "stop", "id": self.stop_id})
        return q, status

    def stop_failing(self):
        """A stop was requested more than a second ago and the Jetson has not confirmed it."""
        return self.stop_id is not None and time.time() - self.stop_t0 > 1.0

    def send(self, cmd):
        """Returns None, or the reason why nothing was sent."""
        ident = next(self.ids)
        if cmd["cmd"] == "stop":
            self.stop_id = ident
            self.stop_t = self.stop_t0 = time.time()
        elif self.stop_id is not None:
            return "the last stop is not confirmed by the Jetson yet"
        elif self.seen is None:
            return self.note
        return self.transmit({**cmd, "id": ident, "seen": self.seen})

    def transmit(self, msg):
        ws = self.ws
        if ws is None:
            return self.note
        try:
            ws.send_binary(b"\x01" + struct.pack("<I", 1) + cdr_string(json.dumps(msg)))
        except (OSError, websocket.WebSocketException) as e:
            return f"not sent: {e}"
        return None

    def run(self):
        while True:
            try:
                ws = websocket.create_connection(self.url, timeout=5, subprotocols=["foxglove.sdk.v1"])
                try:
                    self.receive(ws)
                finally:
                    self.ws = None
                    ws.close()
            except (OSError, ValueError, KeyError, struct.error, websocket.WebSocketException) as e:
                self.note = f"robot link: {e}"
                time.sleep(1)

    def receive(self, ws):
        self.note = f"{STATE} not advertised (run_robot.sh on the Jetson?)"
        ws.send(json.dumps({"op": "advertise", "channels": [
            {"id": 1, "topic": COMMAND, "encoding": "cdr", "schemaName": STRING}]}))
        self.ws = ws
        channel, sub = None, 0
        while True:
            pkt = ws.recv()
            if not pkt:
                raise websocket.WebSocketConnectionClosedException("connection closed")
            if isinstance(pkt, str):
                msg = json.loads(pkt)
                if msg["op"] == "unadvertise" and channel in msg["channelIds"]:
                    channel, self.note = None, f"{STATE} stopped"
                for ch in msg["channels"] if msg["op"] == "advertise" else []:
                    if ch["topic"] == STATE and ch["encoding"] == "cdr" and ch["schemaName"] == STRING:
                        channel, sub = ch["id"], sub + 1
                        ws.send(json.dumps({"op": "subscribe", "subscriptions": [{"id": sub, "channelId": channel}]}))
                        self.note = f"waiting for {STATE}"
            elif pkt[0] == 1 and struct.unpack_from("<I", pkt, 1)[0] == sub:
                msg = json.loads(Cdr(pkt[13:]).string())
                with self.lock:
                    self.seen = msg["now"]
                    self.note = "no new robot messages"
                    if "q" in msg:
                        self.q = msg["q"]
                    elif "status" in msg:
                        self.status = msg["status"]


if __name__ == "__main__":
    link, n, status, last = RobotLink(), 0, None, None
    while True:
        t = time.time()
        while time.time() - t < 1:
            q, new = link.poll()
            n, last, status = n + (q is not None), q or last, new or status
            time.sleep(0.005)
        print(f"{n} Hz", [round(57.29578 * x, 1) for x in last] if last else link.note, status, flush=True)
        n = 0
