#!/usr/bin/env python3
"""Move the Gazebo UR10 to a target tool0 pose and measure how close it got.

Commanding: own FK/IK (numpy) -> FollowJointTrajectory on the sim's
scaled_joint_trajectory_controller.
Measuring: Gazebo's own link poses (/world/empty/pose/info over gz-transport),
not our FK, not ROS TF.  tool0 sits at the wrist_3_link origin, so the measured
pose is wrist_3_link expressed in base_link.

  python3 gz_goto_pose.py --xyz 0.6,0.2,0.4 --rpy 180,0,0
  python3 gz_goto_pose.py --scenario 10 --seed 1 --out /out
"""
import argparse
import json
import math
import sys
import threading
import time
from dataclasses import asdict, dataclass

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
          "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
ACTION = "/scaled_joint_trajectory_controller/follow_joint_trajectory"
WORLD = "empty"
POS_TOL_M = 0.01

# UR10 (CB3) DH, matches ur_description/config/ur10/default_kinematics.yaml
D = [0.1273, 0.0, 0.0, 0.163941, 0.1157, 0.0922]
A = [0.0, -0.612, -0.5723, 0.0, 0.0, 0.0]
ALPHA = [math.pi / 2, 0.0, 0.0, math.pi / 2, -math.pi / 2, 0.0]
# ROS base_link is the DH base frame rotated by pi about z.
BASE_LINK_T_DH = np.diag([-1.0, -1.0, 1.0, 1.0])
# Joint limits kept inside the sim's soft limits (0.15 rad margin); elbow is +-pi on UR10.
Q_LIM = np.array([2 * math.pi, 2 * math.pi, math.pi, 2 * math.pi, 2 * math.pi, 2 * math.pi]) - 0.2
HOME = np.array([0.0, -1.9, 1.9, -1.57, -1.57, 0.0])


@dataclass
class Target:
    xyz: tuple    # base_link frame, metres
    quat: tuple   # xyzw


@dataclass
class Trial:
    idx: int
    target: Target
    q_cmd: list
    measured_xyz: list
    pos_err_m: float
    rot_err_deg: float
    t_start: float  # seconds since recording start
    t_end: float
    ok: bool


# ---------- math ----------

def rpy_to_quat(r, p, y):
    cr, sr, cp, sp, cy, sy = (math.cos(r / 2), math.sin(r / 2), math.cos(p / 2),
                              math.sin(p / 2), math.cos(y / 2), math.sin(y / 2))
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def quat_to_rot(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def pose_matrix(xyz, quat):
    T = np.eye(4)
    T[:3, :3] = quat_to_rot(quat)
    T[:3, 3] = xyz
    return T


def rot_angle(R):
    return math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2)))


def rot_log(R):
    """Axis-angle vector of R."""
    th = rot_angle(R)
    if th < 1e-9:
        return np.zeros(3)
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if math.pi - th < 1e-6:  # near pi: pick axis from the diagonal
        ax = np.sqrt(np.maximum((np.diag(R) + 1) / 2, 0))
        ax *= np.sign(v + (v == 0))
        return th * ax / np.linalg.norm(ax)
    return th * v / (2 * math.sin(th))


def fk_frames(q):
    """base_link-frame transforms of DH frames 0..6 (6 = tool0)."""
    T = BASE_LINK_T_DH.copy()
    frames = [T]
    for i in range(6):
        ct, st = math.cos(q[i]), math.sin(q[i])
        ca, sa = math.cos(ALPHA[i]), math.sin(ALPHA[i])
        T = T @ np.array([[ct, -st * ca, st * sa, A[i] * ct],
                          [st, ct * ca, -ct * sa, A[i] * st],
                          [0, sa, ca, D[i]],
                          [0, 0, 0, 1]])
        frames.append(T)
    return frames


def fk(q):
    return fk_frames(q)[-1]


def jacobian(q):
    fr = fk_frames(q)
    p = fr[-1][:3, 3]
    J = np.zeros((6, 6))
    for i in range(6):
        z, o = fr[i][:3, 2], fr[i][:3, 3]
        J[:3, i] = np.cross(z, p - o)
        J[3:, i] = z
    return J


def ik(T_goal, seed, iters=300):
    """Damped least squares from one seed. Returns q or None."""
    q = np.array(seed, float)
    for _ in range(iters):
        T = fk(q)
        e = np.concatenate([T_goal[:3, 3] - T[:3, 3], rot_log(T_goal[:3, :3] @ T[:3, :3].T)])
        if np.linalg.norm(e[:3]) < 1e-7 and np.linalg.norm(e[3:]) < 1e-6:
            return q if np.all(np.abs(q) <= Q_LIM) else None
        J = jacobian(q)
        lam = 0.05
        q = q + J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), e)
    return None


def path_clear(q0, q1, n=30):
    """Every interpolated config keeps the arm above the ground and out of the base."""
    for s in np.linspace(0, 1, n):
        fr = fk_frames(q0 + s * (q1 - q0))
        for T in fr[2:]:  # elbow onward
            x, y, z = T[:3, 3]
            if z < 0.08:
                return False
            if z < 0.35 and math.hypot(x, y) < 0.25:
                return False
    return True


def solve(T_goal, q_now, rng=None):
    """Joint solution closest to q_now whose straight joint path is clear."""
    rng = rng or np.random.default_rng(0)
    seeds = [q_now, HOME] + [rng.uniform(-math.pi, math.pi, 6) for _ in range(30)]
    best = None
    for s in seeds:
        q = ik(T_goal, s)
        if q is None or not path_clear(q_now, q):
            continue
        if best is None or np.abs(q - q_now).max() < np.abs(best - q_now).max():
            best = q
    return best


# ---------- Gazebo ground truth + target marker ----------

class Gazebo:
    MARKER = """<sdf version="1.9"><model name="target"><static>true</static><link name="l">
<visual name="ball"><geometry><sphere><radius>0.025</radius></sphere></geometry>
<material><ambient>1 0.8 0 1</ambient><diffuse>1 0.8 0 1</diffuse><emissive>0.5 0.4 0 1</emissive></material></visual>
{axes}</link></model></sdf>"""
    AXIS = """<visual name="{n}"><pose>{p} {r}</pose><geometry><cylinder><radius>0.006</radius>
<length>0.12</length></cylinder></geometry><material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse>
<emissive>{c} 1</emissive></material></visual>"""

    def __init__(self):
        self.node = GzNode()
        self.lock = threading.Lock()
        self.poses = {}
        if not self.node.subscribe(Pose_V, f"/world/{WORLD}/pose/info", self._on_poses):
            raise RuntimeError("cannot subscribe to Gazebo pose/info")

    def _on_poses(self, msg):
        got = {}
        for p in msg.pose:
            if p.name in ("base_link", "wrist_3_link"):
                got[p.name] = pose_matrix(
                    (p.position.x, p.position.y, p.position.z),
                    (p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w))
        if len(got) == 2:
            with self.lock:
                self.poses = got

    def tool0_in_base_link(self):
        """Gazebo's wrist_3_link (= tool0) pose expressed in base_link, or None."""
        with self.lock:
            if not self.poses:
                return None
            return np.linalg.inv(self.poses["base_link"]) @ self.poses["wrist_3_link"]

    def _call(self, service, req, req_type):
        """Service reply; retries while gz-transport discovery is still finding the server."""
        end = time.time() + 15.0
        while time.time() < end:
            ok, rep = self.node.request(service, req, req_type, Boolean, 3000)
            if ok:
                return rep.data
            time.sleep(0.5)
        raise RuntimeError(f"gz service {service} unreachable")

    def spawn_marker(self):
        axes = "".join(self.AXIS.format(n=n, p=p, r=r, c=c) for n, p, r, c in [
            ("x", "0.06 0 0", "0 1.5708 0", "1 0 0"),
            ("y", "0 0.06 0", "1.5708 0 0", "0 1 0"),
            ("z", "0 0 0.06", "0 0 0", "0 0 1")])
        gone = Entity()  # drop a marker left by an earlier run; absent is fine
        gone.name, gone.type = "target", Entity.MODEL
        self._call(f"/world/{WORLD}/remove", gone, Entity)
        req = EntityFactory()
        req.sdf = self.MARKER.format(axes=axes)
        req.pose.position.z = -1.0  # parked below ground until the first target
        if not self._call(f"/world/{WORLD}/create", req, EntityFactory):
            raise RuntimeError("could not spawn the target marker")

    def move_marker(self, T):
        """T is in base_link; base_link is fixed at the world origin in this sim."""
        req = Pose()
        req.name = "target"
        x, y, z = T[:3, 3]
        qx, qy, qz, qw = mat_to_quat(T[:3, :3])
        req.position.x, req.position.y, req.position.z = x, y, z
        req.orientation.x, req.orientation.y, req.orientation.z, req.orientation.w = qx, qy, qz, qw
        if not self._call(f"/world/{WORLD}/set_pose", req, Pose):
            raise RuntimeError("could not move the target marker")


def mat_to_quat(R):
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return (x, y, z, w)


# ---------- ROS side: joint states + trajectory ----------

class Arm:
    def __init__(self, node, max_vel):
        self.node = node
        self.max_vel = max_vel
        self.q = None
        node.create_subscription(JointState, "/joint_states", self._on_js, 10)
        self.client = ActionClient(node, FollowJointTrajectory, ACTION)

    def _on_js(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(j in pos for j in JOINTS):
            self.q = np.array([pos[j] for j in JOINTS])

    def wait_ready(self, timeout=60.0):
        end = time.time() + timeout
        while (self.q is None or not self.client.server_is_ready()) and time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        if self.q is None or not self.client.server_is_ready():
            raise RuntimeError("no /joint_states or trajectory action server")

    def move(self, q_goal):
        dur = max(2.0, float(np.abs(q_goal - self.q).max()) / self.max_vel)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in q_goal]
        pt.velocities = [0.0] * 6
        pt.time_from_start = Duration(sec=int(dur), nanosec=int((dur % 1) * 1e9))
        goal.trajectory.points = [pt]
        fut = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.node, fut)
        handle = fut.result()
        if not handle.accepted:
            raise RuntimeError("trajectory goal rejected")
        res = handle.get_result_async()
        rclpy.spin_until_future_complete(self.node, res)
        return res.result().result.error_code


def settle(gz, node, timeout=6.0, still_m=5e-5, window=0.5):
    """Wait until Gazebo's tool0 stops moving; return its final pose."""
    end = time.time() + timeout
    last, since = None, time.time()
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
        T = gz.tool0_in_base_link()
        if T is None:
            continue
        if last is None or np.linalg.norm(T[:3, 3] - last[:3, 3]) > still_m:
            last, since = T, time.time()
        elif time.time() - since >= window:
            return T
    return gz.tool0_in_base_link()


# ---------- scenario ----------

def sample_targets(n, seed, q_start):
    """n reachable targets with clear joint paths, chained from q_start."""
    rng = np.random.default_rng(seed)
    out, q = [], q_start
    while len(out) < n:
        r, th, z = rng.uniform(0.45, 1.0), rng.uniform(-2.6, 2.6), rng.uniform(0.15, 0.9)
        rpy = (math.pi + rng.uniform(-0.5, 0.5), rng.uniform(-0.5, 0.5), rng.uniform(-math.pi, math.pi))
        tgt = Target(xyz=(r * math.cos(th), r * math.sin(th), z), quat=rpy_to_quat(*rpy))
        q_sol = solve(pose_matrix(tgt.xyz, tgt.quat), q, rng)
        if q_sol is not None:
            out.append(tgt)
            q = q_sol
    return out


def srt_time(t):
    t = max(0.0, t)
    ms = int(round(t * 1000))
    return f"{ms // 3600000:02}:{ms // 60000 % 60:02}:{ms // 1000 % 60:02},{ms % 1000:03}"


def write_srt(path, entries):
    with open(path, "w") as f:
        for i, (a, b, text) in enumerate(entries, 1):
            f.write(f"{i}\n{srt_time(a)} --> {srt_time(b)}\n{text}\n\n")


def run_trial(idx, tgt, arm, gz, node, clock):
    T_goal = pose_matrix(tgt.xyz, tgt.quat)
    gz.move_marker(T_goal)
    t_start = clock()
    q_cmd = solve(T_goal, arm.q)
    if q_cmd is None:
        return Trial(idx, tgt, [], [], float("nan"), float("nan"), t_start, clock(), False)
    time.sleep(0.8)  # let the viewer see the new target before the arm moves
    err_code = arm.move(q_cmd)
    if err_code != 0:
        node.get_logger().warn(f"trajectory error_code={err_code}")
    T = settle(gz, node)
    pos_err = float(np.linalg.norm(T[:3, 3] - T_goal[:3, 3]))
    rot_err = math.degrees(rot_angle(T_goal[:3, :3].T @ T[:3, :3]))
    return Trial(idx, tgt, [round(float(v), 6) for v in q_cmd],
                 [round(float(v), 6) for v in T[:3, 3]], pos_err, rot_err,
                 t_start, clock(), pos_err < POS_TOL_M)


def fmt_xyz(xyz):
    return "(" + ", ".join(f"{v:+.3f}" for v in xyz) + ") m"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--xyz", help="target tool0 position in base_link [m], e.g. 0.6,0.2,0.4")
    ap.add_argument("--rpy", default="180,0,0", help="target tool0 roll,pitch,yaw [deg] (default 180,0,0)")
    ap.add_argument("--scenario", type=int, metavar="N", help="run N random reachable targets")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--max-vel", type=float, default=0.8, help="max joint speed [rad/s]")
    ap.add_argument("--out", default="/out", help="directory for gz_scenario.json/.srt")
    ap.add_argument("--t0-file", help="file holding the recording start (epoch s) to time the .srt")
    args = ap.parse_args()
    if bool(args.xyz) == bool(args.scenario):
        ap.error("give exactly one of --xyz or --scenario")

    t0 = float(open(args.t0_file).read()) if args.t0_file else time.time()
    clock = lambda: time.time() - t0  # noqa: E731

    rclpy.init()
    node = rclpy.create_node("gz_goto_pose")
    arm = Arm(node, args.max_vel)
    gz = Gazebo()
    arm.wait_ready()
    gz.spawn_marker()
    while gz.tool0_in_base_link() is None:
        rclpy.spin_once(node, timeout_sec=0.1)

    if args.xyz:
        xyz = tuple(float(v) for v in args.xyz.split(","))
        rpy = [math.radians(float(v)) for v in args.rpy.split(",")]
        targets = [Target(xyz, rpy_to_quat(*rpy))]
    else:
        targets = sample_targets(args.scenario, args.seed, arm.q)

    trials, subs = [], []
    for i, tgt in enumerate(targets, 1):
        tr = run_trial(i, tgt, arm, gz, node, clock)
        trials.append(tr)
        verdict = "PASS" if tr.ok else "FAIL"
        print(f"Trial {i}: target {fmt_xyz(tgt.xyz)}  pos err {tr.pos_err_m * 1000:.4f} mm  "
              f"rot err {tr.rot_err_deg:.4f} deg  {verdict}", flush=True)
        head = f"Trial {i}/{len(targets)}: target {fmt_xyz(tgt.xyz)}"
        subs.append((tr.t_start, tr.t_end, head + "\nmoving..."))
        subs.append((tr.t_end, tr.t_end + 2.0,
                     head + f"\nerr {tr.pos_err_m * 1000:.3f} mm, {tr.rot_err_deg:.3f} deg  {verdict}"))
        time.sleep(2.0)  # hold the result on screen

    n_ok = sum(t.ok for t in trials)
    summary = f"{n_ok}/{len(trials)} trials within {POS_TOL_M * 1000:.0f} mm"
    print(summary, flush=True)
    if args.scenario:
        t = clock()
        subs.append((t, t + 4.0, f"RESULT: {summary}\n(measured from Gazebo link poses)"))
        write_srt(f"{args.out}/gz_scenario.srt", subs)
        with open(f"{args.out}/gz_scenario.json", "w") as f:
            json.dump({"seed": args.seed, "tolerance_m": POS_TOL_M,
                       "measurement": "Gazebo /world/empty/pose/info: wrist_3_link (=tool0) in base_link",
                       "passed": n_ok, "total": len(trials),
                       "trials": [asdict(t) for t in trials]}, f, indent=2)
        time.sleep(4.0)
    node.destroy_node()
    rclpy.shutdown()
    return 0 if n_ok == len(trials) else 1


if __name__ == "__main__":
    sys.exit(main())
