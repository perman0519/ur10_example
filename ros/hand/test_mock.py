"""Integration test inside the isolated Jazzy container, never against a real bridge."""
import json
import os
from pathlib import Path
import signal
import socket
import time
import unittest

import rclpy
from controller_manager_msgs.srv import ListControllers
from std_srvs.srv import Trigger


class MockDriver(unittest.TestCase):
    def setUp(self):
        self.assertTrue(Path("/.dockerenv").exists(), "only run inside docker_mock.sh --test")
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        self.node = rclpy.create_node("test_hand_mock")
        self.addCleanup(self.node.destroy_node)
        self.services = {name: self.node.create_client(Trigger, "/hand/" + name)
                         for name in ("stop", "reset", "trip")}
        self.listing = self.node.create_client(ListControllers, "/controller_manager/list_controllers")
        for client in [*self.services.values(), self.listing]:
            self.assertTrue(client.wait_for_service(30))
        self.sock = socket.create_connection(("127.0.0.1", 9877), 3)
        self.addCleanup(self.sock.close)
        self.stream = self.sock.makefile("rb")
        self.addCleanup(self.stream.close)
        self.seq = 0
        self.until(lambda v: v["ready"], 45)

    def read(self):
        v = json.loads(self.stream.readline())
        self.assertIs(v["mock"], True)
        self.state = v
        return v

    def until(self, check, seconds=3):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if check(self.read()):
                return self.state
        self.fail(str(self.state))

    def send(self, op, **fields):
        self.seq += 1
        v = self.state
        packet = dict(op=op, epoch=v["epoch"], mock=True, tick=v["tick"], seq=self.seq,
                      track=1, x=0.5, y=0.5, pinch=1.05, grip=False, age=0.01)
        packet.update(fields)
        self.sock.sendall((json.dumps(packet) + "\n").encode())

    def arm(self, **fields):
        self.until(lambda v: v["ready"])
        self.send("arm", **fields)
        self.until(lambda v: v["active"])

    def call(self, name):
        future = self.services[name].call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=2)
        self.assertTrue(future.done() and future.result().success, name)

    def test_camera_between_control_ticks(self):
        # 25 fps with 65 ms of capture/inference delay. Each new frame arrives
        # before the previous 120 ms lease ends, but the next 50 Hz tick can be late.
        self.arm(age=0.065)
        for _ in range(25):
            self.assertTrue(self.read()["active"], self.state)
            self.send("follow", age=0.065)
            self.assertTrue(self.read()["active"], self.state)
        self.send("stop")
        self.until(lambda v: not v["active"])
        self.assertEqual(self.state["reason"], "paused")
        for flag, reason in (("lost", "Mac tracking lost"), ("feedback_late", "Mac feedback delayed")):
            self.arm()
            self.send("stop", **{flag: True})
            self.until(lambda v: not v["active"])
            self.assertEqual(self.state["reason"], reason)

    def test_motion_and_interlocks(self):
        original = self.state
        self.assertFalse(original["active"])
        self.send("arm", tick=original["tick"] - 0.2)
        self.until(lambda v: v["epoch"] != original["epoch"])
        self.assertFalse(self.state["active"])
        self.send("arm", grip=True, pinch=0)
        self.until(lambda v: "match pinch" in v["reason"])
        self.assertFalse(self.state["active"])
        self.arm(grip=True)
        for i in range(45):
            self.send("follow", grip=True, x=0.5 + i * 0.001, y=0.5 - i * 0.001, pinch=1.05 - i * 0.007)
            self.assertTrue(self.read()["active"], self.state)
        self.assertGreater(max(abs(a - b) for a, b in zip(self.state["q"], original["q"])), 0.005)
        self.assertLess(self.state["width"], original["width"] - 0.001)
        old = self.state
        stopped = self.until(lambda v: not v["active"])
        self.assertLess(stopped["tick"] - old["tick"], 0.17)
        self.assertIn("timeout", stopped["reason"])
        self.send("follow", epoch=old["epoch"])
        self.until(lambda v: v["ready"])
        self.assertFalse(self.state["active"])
        self.arm()
        self.send("follow", track=2)
        self.until(lambda v: not v["active"])
        self.assertIn("changed", self.state["reason"])
        self.arm()
        held_seq = self.seq
        for _ in range(12):
            self.send("follow", seq=held_seq)
            if not self.read()["active"]:
                break
        self.assertFalse(self.state["active"], "replaying one frame must not extend the deadline")
        self.assertIn("timeout", self.state["reason"])
        self.arm()
        self.send("stop")
        self.until(lambda v: not v["active"])
        self.arm()
        self.call("stop")
        self.until(lambda v: v["locked"])
        self.send("arm")
        self.assertFalse(self.read()["active"])
        self.call("reset")
        self.until(lambda v: v["ready"])
        self.assertFalse(self.state["active"])
        self.arm()
        for _ in range(8):
            self.send("follow", x=0.51)
            self.assertTrue(self.read()["active"])
        # Suspend only the dedicated mock process. The guard must act on its own.
        candidates = []
        for path in Path("/proc").glob("[0-9]*/cmdline"):
            try:
                command = path.read_bytes()
            except (FileNotFoundError, ProcessLookupError):
                continue
            if command.endswith((b"/ur_hand_bridge\0--docker-mock\0", b"/ur_hand_bridge\0--mock\0")):
                candidates.append(path)
        self.assertEqual(len(candidates), 1)
        pid = int(candidates[0].parent.name)
        os.kill(pid, signal.SIGSTOP)
        try:
            self.assert_inactive()
        finally:
            os.kill(pid, signal.SIGCONT)
        self.until(lambda v: not v["active"] and v["locked"])
        self.call("trip")  # Repeated trip remains latched.
        self.assert_inactive()

    def assert_inactive(self):
        end = time.monotonic() + 3
        while time.monotonic() < end:
            future = self.listing.call_async(ListControllers.Request())
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=1)
            if future.done() and any(c.name == "scaled_joint_trajectory_controller" and c.state == "inactive"
                                     for c in future.result().controller):
                return
        self.fail("controller still active after independent trip")


if __name__ == "__main__":
    unittest.main(verbosity=2)
