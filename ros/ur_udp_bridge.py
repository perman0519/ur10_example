"""UDP <-> ROS 2 bridge between the host PC (MuJoCo) and the UR driver (native ROS 2 Jazzy).

Robot -> host (to UDP_HOST:UDP_PORT)
    {"q": [6 rad], "t": stamp}                        every /joint_states message
    {"status": {...}}                                  2 Hz: program running, last goal state, message

host -> Robot (listens on CMD_BIND:CMD_PORT, default 127.0.0.1)
    {"cmd": "move", "q": [6 rad], "id": n}           move to joint target (safely time-scaled)
    {"cmd": "traj", "dt": s, "points": [[6 rad], ...]} play a sampled trajectory (e.g. the demo motion);
                                                       first point must equal the current pose
    {"cmd": "stop"}                                    cancel the running goal -> robot holds position

The same messages go over two ROS topics (std_msgs/String, JSON), for MuJoCo on another computer through
foxglove_bridge (mac/robot_link.py):
    /mujoco/state     "q" messages (max STATE_HZ) and "status", each with "now" = time of this computer
    /mujoco/command   as above, plus
                      "seen": the newest "now" the sender had -> late move / traj commands are rejected
                      "id":   echoed as "last_id" in the status once the command was handled
    The status answers every move / traj with "reply": {"id": n, "accepted": bool, "reason": str}, as soon as
    this bridge rejects it or the trajectory controller accepts / rejects it.

Service /mujoco/start_program (std_srvs/Trigger): start the pendant program loaded on the robot (dashboard server)

Safety (enforced here, independent of the host side):
  * rejects targets outside joint limits / wrong length / NaN
  * duration = max(MIN_DURATION, max|dq| / MAX_JOINT_VEL)   (pendant speed slider scales it further)
  * trajectories: every segment must stay under MAX_JOINT_VEL, start at the current pose, end at rest
  * rejects moves while the External Control program is not running (unless REQUIRE_PROGRAM=false)
  * rejects moves when no fresh /joint_states
"""
import json
import math
import os
import socket
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint

UR_JOINTS = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]
LIMITS = [(-2 * math.pi, 2 * math.pi)] * 2 + [(-math.pi, math.pi)] + [(-2 * math.pi, 2 * math.pi)] * 3

MAX_JOINT_VEL = float(os.environ.get("MAX_JOINT_VEL", "0.26"))  # rad/s  (~15 deg/s)
MIN_DURATION = float(os.environ.get("MIN_DURATION", "2.0"))  # s
# allowed lag behind the plan (rad) before the controller aborts; driver default 0.2 aborts on short stalls
PATH_TOLERANCE = float(os.environ.get("PATH_TOLERANCE", "0.2"))
REQUIRE_PROGRAM = os.environ.get("REQUIRE_PROGRAM", "true").lower() != "false"
USE_MOCK = os.environ.get("USE_MOCK", "false").lower() == "true"  # mock hardware has no encoder noise
ACTION = "/scaled_joint_trajectory_controller/follow_joint_trajectory"
FROZEN_S = 2.0
STATE_HZ = 50.0
MAX_COMMAND_AGE = 1.0  # s, round trip: state message -> sender -> command
ROBOT_IP = os.environ.get("ROBOT_IP", "192.168.0.100")
TRAJ_MAX_POINTS = 1500
TRAJ_MAX_SECONDS = 360.0  # pick demo runs 3-5 min

STATUS_NAMES = {
    GoalStatus.STATUS_UNKNOWN: "unknown",
    GoalStatus.STATUS_ACCEPTED: "accepted",
    GoalStatus.STATUS_EXECUTING: "executing",
    GoalStatus.STATUS_CANCELING: "canceling",
    GoalStatus.STATUS_SUCCEEDED: "succeeded",
    GoalStatus.STATUS_CANCELED: "canceled",
    GoalStatus.STATUS_ABORTED: "aborted",
}


def to_duration(t):
    return Duration(sec=int(t), nanosec=int((t % 1) * 1e9))


def start_pendant_program(ip):
    """Play the program loaded on the pendant (External Control) over the dashboard server.
    The program itself does not move the robot; it only lets the driver in. Returns (started, note)."""
    def ask(cmd):
        with socket.create_connection((ip, 29999), timeout=2.0) as s:
            s.recv(1024)  # welcome line
            s.sendall((cmd + "\n").encode())
            return s.recv(1024).decode().strip()
    try:
        mode, safety = ask("robotmode"), ask("safetymode")
        if "RUNNING" not in mode:
            return False, f"robot not ready ({mode}): power on + release brakes on the pendant"
        if "NORMAL" not in safety:
            return False, f"{safety}: clear the stop on the pendant"
        ask("close popup")
        reply = ask("play")
    except OSError as e:
        return False, f"dashboard server {ip}:29999 not reachable ({e})"
    if reply.lower().startswith("starting"):
        return True, "pendant program started"
    return False, f"play failed: {reply} (press Play on the pendant)"


def resolve(host, tries=30):
    for _ in range(tries):
        try:
            return socket.gethostbyname(host)
        except socket.gaierror:
            time.sleep(1)
    raise RuntimeError(f"cannot resolve {host}")


class Bridge(Node):
    def __init__(self):
        super().__init__("ur_udp_bridge")
        host = os.environ.get("UDP_HOST", "127.0.0.1")
        self.out_addr = (resolve(host), int(os.environ.get("UDP_PORT", "9870")))
        cmd_port = int(os.environ.get("CMD_PORT", "9871"))

        self.out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.inp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.inp.bind((os.environ.get("CMD_BIND", "127.0.0.1"), cmd_port))

        self.q = None
        self.q_time = 0.0
        self.q_changed = 0.0  # last time any joint value changed (frozen-data watchdog)
        self.program_running = None
        self.goal_handle = None
        self.cancel_requested = False
        self.goal_state = "idle"
        self.message = "ready"
        self.n_sent = 0
        self.lock = threading.Lock()
        self.last_id = None
        self.reply = None
        self.state_time = 0.0

        self.create_subscription(JointState, "/joint_states", self.on_js, 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, "/io_and_status_controller/robot_program_running",
                                 self.on_program, latched)
        self.action = ActionClient(self, FollowJointTrajectory, ACTION)

        self.state = self.create_publisher(String, "/mujoco/state", 10)
        self.create_subscription(String, "/mujoco/command", self.on_command, 10)
        self.create_service(Trigger, "/mujoco/start_program", self.on_start_program,
                            callback_group=MutuallyExclusiveCallbackGroup())

        self.create_timer(0.5, self.send_status)
        self.create_timer(5.0, self.report)
        threading.Thread(target=self.rx_loop, daemon=True).start()

        self.get_logger().info(
            f"joint_states -> udp://{self.out_addr[0]}:{self.out_addr[1]} | commands <- udp :{cmd_port} | "
            f"max {math.degrees(MAX_JOINT_VEL):.0f} deg/s, min {MIN_DURATION:.1f} s, "
            f"require program: {REQUIRE_PROGRAM}")

    # ---------------- robot -> host ----------------
    def on_js(self, msg: JointState):
        idx = {n: i for i, n in enumerate(msg.name)}
        q = []
        for j in UR_JOINTS:
            k = idx.get(j)
            if k is None:
                k = next((i for n, i in idx.items() if n.endswith(j)), None)
            if k is None:
                return
            q.append(float(msg.position[k]))
        now = time.time()
        with self.lock:
            if q != self.q:
                self.q_changed = now
            self.q, self.q_time = q, now
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.out.sendto(json.dumps({"t": t, "q": q}).encode(), self.out_addr)
        self.n_sent += 1
        if now - self.state_time >= 1 / STATE_HZ:
            self.state_time = now
            self.state.publish(String(data=json.dumps({"t": t, "q": q, "now": now})))

    def on_program(self, msg: Bool):
        if msg.data != self.program_running:
            self.get_logger().info(f"External Control program running: {msg.data}")
        self.program_running = msg.data

    def frozen(self):
        # A live robot always shows encoder noise; bit-identical values for 2 s mean the
        # driver lost RTDE (e.g. robot rebooted) or the brakes are engaged.
        return not USE_MOCK and self.q is not None and time.time() - self.q_changed > FROZEN_S

    def send_status(self):
        st = {"program_running": self.program_running, "goal": self.goal_state, "msg": self.message,
              "require_program": REQUIRE_PROGRAM, "frozen": self.frozen(), "max_joint_vel": MAX_JOINT_VEL,
              "last_id": self.last_id, "reply": self.reply}
        self.out.sendto(json.dumps({"status": st}).encode(), self.out_addr)
        self.state.publish(String(data=json.dumps({"status": st, "now": time.time()})))

    def report(self):
        frozen = " | DATA FROZEN (robot off/brakes on, or driver lost RTDE -> ./restart_robot.sh)" \
            if self.frozen() else ""
        self.get_logger().info(f"joint_states {self.n_sent / 5:.0f} Hz | goal: {self.goal_state} | "
                               f"{self.message}{frozen}")
        self.n_sent = 0

    # ---------------- host -> robot ----------------
    def rx_loop(self):
        while rclpy.ok():
            try:
                pkt, _ = self.inp.recvfrom(65535)
                cmd = json.loads(pkt)
                self.execute(cmd)
            except Exception as e:  # malformed packet
                self.set_msg(f"bad packet: {e}")

    def on_command(self, msg: String):
        try:
            cmd = json.loads(msg.data)
            if cmd.get("cmd") != "stop":
                age = time.time() - float(cmd["seen"])
                if not 0 <= age <= MAX_COMMAND_AGE:
                    self.last_id = cmd.get("id")
                    return self.reject(cmd.get("id"), f"command arrived {age:.1f} s late (network)")
            self.execute(cmd)
            self.last_id = cmd.get("id")
            self.send_status()
        except Exception as e:  # malformed message
            self.set_msg(f"bad command: {e}")

    def execute(self, cmd):
        if cmd.get("cmd") == "stop":
            self.stop()
        elif cmd.get("cmd") == "move":
            self.move(cmd.get("q"), cmd.get("id"))
        elif cmd.get("cmd") == "traj":
            self.traj(cmd.get("points"), cmd.get("dt"), cmd.get("id"))

    def on_start_program(self, _, response):
        if USE_MOCK:
            response.success, response.message = False, "mock hardware: the real pendant is left alone"
        else:
            self.set_msg("starting the pendant program ...", warn=False)
            response.success, response.message = start_pendant_program(ROBOT_IP)
        self.set_msg(response.message, warn=not response.success)
        return response

    def answer(self, ident, accepted, reason):
        self.reply = {"id": ident, "accepted": accepted, "reason": reason}
        self.send_status()

    def reject(self, ident, reason):
        self.set_msg("rejected: " + reason)
        self.answer(ident, False, reason)

    def set_msg(self, text, warn=True):
        self.message = text
        (self.get_logger().warn if warn else self.get_logger().info)(text)

    def stop(self):
        gh = self.goal_handle
        if self.goal_state == "accepted":
            self.cancel_requested = True
            self.set_msg("STOP: goal will be canceled as soon as the controller answers")
        elif gh is not None and self.goal_state == "executing":
            gh.cancel_goal_async()
            self.set_msg("STOP: goal canceled, robot holds position")
        else:
            self.set_msg("STOP: nothing running", warn=False)

    def parse_point(self, target):
        """-> (list of 6 floats, None) or (None, reason)"""
        if not isinstance(target, list) or len(target) != 6:
            return None, "target must be 6 joint values"
        try:
            target = [float(x) for x in target]
        except (TypeError, ValueError):
            return None, "non-numeric target"
        if not all(math.isfinite(x) for x in target):
            return None, "NaN/inf in target"
        for j, (x, (lo, hi)) in enumerate(zip(target, LIMITS)):
            if not lo <= x <= hi:
                return None, f"{UR_JOINTS[j]} = {math.degrees(x):.1f} deg out of range"
        return target, None

    def robot_ready(self):
        """-> (current q, None) or (None, reason)"""
        with self.lock:
            q, age = self.q, time.time() - self.q_time
        if q is None or age > 0.5:
            return None, "no fresh /joint_states"
        if self.frozen():
            return None, "joint data frozen (brakes on, or driver lost RTDE -> restart)"
        if REQUIRE_PROGRAM and self.program_running is not True:
            return None, "External Control program is not running on the pendant"
        if self.goal_state in ("accepted", "executing"):
            return None, "previous move still running (Space = stop)"
        if not self.action.server_is_ready():
            return None, "trajectory controller action server not available"
        return q, None

    def send_goal(self, points, msg, ident):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = UR_JOINTS
        goal.trajectory.points = points
        goal.path_tolerance = [JointTolerance(name=j, position=PATH_TOLERANCE) for j in UR_JOINTS]
        self.cancel_requested = False
        self.goal_state = "accepted"
        self.set_msg(msg, warn=False)
        fut = self.action.send_goal_async(goal)
        fut.add_done_callback(lambda f: self.on_goal_response(f, ident, msg))

    def move(self, target, ident=None):
        target, why = self.parse_point(target)
        if why:
            return self.reject(ident, why)
        q, why = self.robot_ready()
        if why:
            return self.reject(ident, why)

        dq = max(abs(a - b) for a, b in zip(target, q))
        duration = max(MIN_DURATION, dq / MAX_JOINT_VEL)

        pt = JointTrajectoryPoint()
        pt.positions = target
        pt.velocities = [0.0] * 6
        pt.time_from_start = to_duration(duration)
        self.send_goal([pt], f"moving: max dq {math.degrees(dq):.1f} deg over {duration:.1f} s "
                             f"(x pendant speed slider)", ident)

    def traj(self, points, dt, ident=None):
        try:
            dt = float(dt)
        except (TypeError, ValueError):
            return self.reject(ident, "dt missing")
        if not 0.02 <= dt <= 0.5:
            return self.reject(ident, "dt must be 0.02..0.5 s")
        if not isinstance(points, list) or not 2 <= len(points) <= TRAJ_MAX_POINTS:
            return self.reject(ident, f"need 2..{TRAJ_MAX_POINTS} points")
        if (len(points) - 1) * dt > TRAJ_MAX_SECONDS:
            return self.reject(ident, f"longer than {TRAJ_MAX_SECONDS:.0f} s")
        pts = []
        for i, p in enumerate(points):
            p, why = self.parse_point(p)
            if why:
                return self.reject(ident, f"point {i}: {why}")
            pts.append(p)
        vmax = max(abs(b[j] - a[j]) / dt for a, b in zip(pts, pts[1:]) for j in range(6))
        if vmax > MAX_JOINT_VEL * 1.05:
            return self.reject(ident, f"{math.degrees(vmax):.1f} deg/s > limit "
                                f"{math.degrees(MAX_JOINT_VEL):.1f} deg/s")
        if max(abs(b - a) for a, b in zip(pts[-2], pts[-1])) / dt > 0.05:  # ~2.9 deg/s
            return self.reject(ident, "must end at rest")
        q, why = self.robot_ready()
        if why:
            return self.reject(ident, why)
        off = max(abs(a - b) for a, b in zip(pts[0], q))
        if off > math.radians(1.0):
            return self.reject(ident, f"starts {math.degrees(off):.1f} deg away from current pose")

        msg_pts = []
        n = len(pts)
        for i, p in enumerate(pts):
            pt = JointTrajectoryPoint()
            pt.positions = p
            if i in (0, n - 1):
                pt.velocities = [0.0] * 6
            else:
                pt.velocities = [(pts[i + 1][j] - pts[i - 1][j]) / (2 * dt) for j in range(6)]
            pt.time_from_start = to_duration((i + 1) * dt)
            msg_pts.append(pt)
        self.send_goal(msg_pts, f"playing trajectory: {n} pts, {n * dt:.1f} s, peak "
                                f"{math.degrees(vmax):.1f} deg/s (x pendant speed slider)", ident)

    def on_goal_response(self, fut, ident, msg):
        gh = fut.result()
        if not gh.accepted:
            self.goal_state = "rejected"
            return self.reject(ident, "the trajectory controller refused the goal")
        self.goal_handle = gh
        self.goal_state = "executing"
        self.answer(ident, True, msg)
        if self.cancel_requested:
            self.stop()
        gh.get_result_async().add_done_callback(self.on_result)

    def on_result(self, fut):
        res = fut.result()
        self.goal_state = STATUS_NAMES.get(res.status, str(res.status))
        err = res.result.error_string
        self.set_msg(f"move {self.goal_state}" + (f": {err}" if err else ""),
                     warn=self.goal_state != "succeeded")


def main():
    rclpy.init()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(Bridge())
    executor.spin()


if __name__ == "__main__":
    main()
