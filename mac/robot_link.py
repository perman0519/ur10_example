"""Robot state and commands through the Jetson: foxglove_bridge (SSH tunnel, port 8765) <-> ros/ur_udp_bridge.py

    python mac/robot_link.py        # print what arrives (sends nothing)
"""
import itertools
import json
import queue
import struct
import threading
import time

import websocket

from d435i_stream import Cdr

URL = "ws://127.0.0.1:8765"
STATE, COMMAND = "/mujoco/state", "/mujoco/command"
STRING = "std_msgs/msg/String"
START_PROGRAM = "/mujoco/start_program"
STOP_RETRY_S = 0.3
REPLY_TIMEOUT_S = 2.0
START_TIMEOUT_S = 20.0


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
        self.move_id, self.move_t = None, 0.0  # move / traj not answered yet
        self.start_id, self.start_t = None, 0.0  # start_program call not answered yet
        self.start_service = None
        self.answers = queue.SimpleQueue()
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
        reply = (status or {}).get("reply") or {}
        if self.move_id is not None:
            if reply.get("id") == self.move_id:
                self.move_id = None
                self.answers.put(("accepted: " if reply["accepted"] else "REJECTED: ") + reply["reason"])
            elif time.time() - self.move_t > REPLY_TIMEOUT_S:
                self.move_id = None
                self.answers.put("NO ANSWER from the Jetson: the robot may still move")
        with self.lock:
            late = self.start_id is not None and time.time() - self.start_t > START_TIMEOUT_S
            if late:
                self.start_id = None
        if late:
            self.answers.put("pendant program: no answer from the Jetson")
        return q, status

    def waiting(self):
        """A move or trajectory was sent and neither accepted nor rejected yet."""
        return self.move_id is not None

    def answer(self):
        """Next answer to a move, trajectory or start_program(), or None."""
        try:
            return self.answers.get_nowait()
        except queue.Empty:
            return None

    def start_program(self):
        """Ask the Jetson to start the pendant program. Returns None, or the reason why nothing was asked."""
        with self.lock:
            if self.start_id is not None:
                return "the pendant program is already being started"
            if self.ws is None:
                return self.note
            if self.start_service is None:
                return f"{START_PROGRAM} not available (run_robot.sh on the Jetson up to date?)"
            self.start_id, self.start_t = next(self.ids) & 0xFFFFFFFF, time.time()
            packet = (b"\x02" + struct.pack("<III", self.start_service, self.start_id, 3) + b"cdr"
                      + b"\x00\x01\x00\x00\x00")
        why = self.transmit_bytes(packet)
        if why:
            with self.lock:
                self.start_id = None
        return why

    def finish_start(self, call, text):
        with self.lock:
            if call != self.start_id:
                return
            self.start_id = None
        self.answers.put(text)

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
        elif self.move_id is not None:
            return "the last command is not answered by the Jetson yet"
        why = self.transmit({**cmd, "id": ident, "seen": self.seen})
        if why is None and cmd["cmd"] != "stop":
            self.move_id, self.move_t = ident, time.time()
        return why

    def transmit(self, msg):
        return self.transmit_bytes(b"\x01" + struct.pack("<I", 1) + cdr_string(json.dumps(msg)))

    def transmit_bytes(self, packet):
        ws = self.ws
        if ws is None:
            return self.note
        try:
            ws.send_binary(packet)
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
                    with self.lock:
                        self.ws, self.start_service, call = None, None, self.start_id
                    ws.close()
                    if call is not None:
                        self.finish_start(call, "pendant program: connection lost before the answer")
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
                for s in msg["services"] if msg["op"] == "advertiseServices" else []:
                    if s["name"] == START_PROGRAM:
                        self.start_service = s["id"]
                if msg["op"] == "unadvertiseServices" and self.start_service in msg["serviceIds"]:
                    self.start_service = None
                if msg["op"] == "serviceCallFailure":
                    self.finish_start(msg["callId"], "pendant program NOT started: " + msg["message"])
            elif pkt[0] == 3:
                _, call, n = struct.unpack_from("<III", pkt, 1)
                r = Cdr(pkt[13 + n:])
                started, text = r.get("?"), r.string()
                self.finish_start(call, f"{text} -> press Enter again" if started
                                  else "pendant program NOT started: " + text)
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
