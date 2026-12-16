"""RobotLink against a fake foxglove_bridge: answers to motions and the start_program service."""
import json
import struct
import sys
import threading
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "mac"))
import robot_link  # noqa: E402
from d435i_stream import Cdr  # noqa: E402
from robot_link import START_PROGRAM, STATE, STRING, RobotLink, cdr_string  # noqa: E402


class FakeSocket:
    def __init__(self):
        self.sent, self.inbox, self.ready = [], [], threading.Condition()

    def push(self, packet):
        with self.ready:
            self.inbox.append(packet)
            self.ready.notify()

    def recv(self):
        with self.ready:
            self.ready.wait_for(lambda: self.inbox)
            return self.inbox.pop(0)

    def send(self, text):
        self.sent.append(json.loads(text))

    def send_binary(self, data):
        self.sent.append(data)

    def close(self):
        pass


def trigger_response(call, success, text):
    data = text.encode() + b"\0"
    body = b"\x00\x01\x00\x00" + bytes([success, 0, 0, 0]) + struct.pack("<I", len(data)) + data
    return b"\x03" + struct.pack("<III", 7, call, 3) + b"cdr" + body


class Link(unittest.TestCase):
    def setUp(self):
        self.ws = FakeSocket()
        connect = robot_link.websocket.create_connection
        self.addCleanup(setattr, robot_link.websocket, "create_connection", connect)
        robot_link.websocket.create_connection = lambda *a, **k: self.ws
        self.link = RobotLink("ws://fake")
        self.ws.push(json.dumps({"op": "advertise", "channels": [
            {"id": 3, "topic": STATE, "encoding": "cdr", "schemaName": STRING}]}))
        self.ws.push(json.dumps({"op": "advertiseServices", "services": [{"id": 7, "name": START_PROGRAM}]}))
        self.status()
        self.until(lambda: self.link.seen is not None)

    def until(self, ready):
        end = time.time() + 2
        while not ready():
            self.assertLess(time.time(), end)
            time.sleep(0.002)

    def status(self, **fields):
        msg = {"status": {"goal": "idle", "last_id": None, "reply": None, **fields}, "now": 100.0}
        self.ws.push(b"\x01" + struct.pack("<IQ", 1, 0) + cdr_string(json.dumps(msg)))

    def next_answer(self):
        found = []
        self.until(lambda: (self.link.poll(), found.append(self.link.answer()), found[-1] is not None)[-1])
        return found[-1]

    def move(self):
        self.assertIsNone(self.link.send({"cmd": "move", "q": [0] * 6}))
        return json.loads(Cdr(self.ws.sent[-1][5:]).string())["id"]

    def test_rejected_move_tells_why(self):
        ident = self.move()
        self.assertTrue(self.link.waiting())
        self.status(last_id=ident, reply={"id": ident, "accepted": False, "reason": "too fast"})
        self.assertEqual(self.next_answer(), "REJECTED: too fast")
        self.assertFalse(self.link.waiting())

    def test_handled_is_not_accepted(self):
        ident = self.move()
        self.status(last_id=ident, reply={"id": ident - 1, "accepted": True, "reason": "older one"})
        self.until(lambda: self.link.poll()[1] is not None)
        self.assertTrue(self.link.waiting())
        self.assertIsNotNone(self.link.send({"cmd": "move", "q": [0] * 6}))
        self.status(last_id=ident, goal="executing", reply={"id": ident, "accepted": True, "reason": "moving"})
        self.assertEqual(self.next_answer(), "accepted: moving")

    def test_stop_is_sent_while_waiting(self):
        self.move()
        self.assertIsNone(self.link.send({"cmd": "stop"}))
        self.assertEqual(json.loads(Cdr(self.ws.sent[-1][5:]).string())["cmd"], "stop")

    def test_missing_answer(self):
        self.move()
        self.link.move_t -= robot_link.REPLY_TIMEOUT_S
        self.assertIn("NO ANSWER", self.next_answer())
        self.assertFalse(self.link.waiting())

    def call(self):
        self.assertIsNone(self.link.start_program())
        op, service, call, n = struct.unpack_from("<BIII", self.ws.sent[-1])
        self.assertEqual((op, service, self.ws.sent[-1][13:13 + n]), (2, 7, b"cdr"))
        return call

    def test_start_program(self):
        for success, text, answer in ((True, "pendant program started", "pendant program started -> press Enter again"),
                                      (False, "robot not ready", "pendant program NOT started: robot not ready")):
            call = self.call()
            self.assertIn("already", self.link.start_program())
            self.ws.push(trigger_response(call, success, text))
            self.assertEqual(self.next_answer(), answer)

    def test_start_program_fails(self):
        self.ws.push(json.dumps({"op": "serviceCallFailure", "serviceId": 7, "callId": self.call(), "message": "gone"}))
        self.assertEqual(self.next_answer(), "pendant program NOT started: gone")

    def test_connection_lost_during_start(self):
        self.call()
        self.ws.push(b"")
        self.assertIn("connection lost", self.next_answer())

    def test_old_jetson_has_no_service(self):
        self.ws.push(json.dumps({"op": "unadvertiseServices", "serviceIds": [7]}))
        self.until(lambda: self.link.start_service is None)
        self.assertIn("not available", self.link.start_program())


if __name__ == "__main__":
    unittest.main()
