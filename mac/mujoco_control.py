"""Control the real UR10 from MuJoCo (macOS).

    mjpython mac/mujoco_control.py

Scene: solid robot = real robot (live), translucent green robot = target.
Set the target with either
  * sliders   : right panel -> Control (pan, lift, elbow, wrist1-3)
  * IK drag   : double-click the orange ball (select), then Ctrl + right-drag = move (+Shift: horizontal),
                Ctrl + left-drag = rotate
Keys
  Enter : send target to the robot (moves slowly, time-scaled in the bridge on the Jetson)
  Space : STOP (cancel the running move, robot holds position)
  `     : reset target to the current real pose  (backtick, left of 1)

Demo mode (sine-wave motion around the CURRENT pose, previewed by the green robot):
    mjpython mac/mujoco_control.py --demo [--amp 15] [--duration 30]
Vision (the Jetson cameras find an object on the table, the robot goes above it and points at it):
    mjpython mac/mujoco_control.py --vision [--target mouse] [--hover 0.05] [--approach 0.15]
  Objects come from /objects/detections (ur10_vision) through foxglove_bridge, see mac/object_stream.py.
  Their class comes from YOLO on the Jetson (/objects/labels, ros/object_classifier.py). By default only a
  "mouse" is a target. Change it while it runs: type in this terminal + Return
    a number (list at the top right of the window) = that object, whatever it is
    a class name (cup) = only objects of that class,  "any" = objects of every kind, also unknown ones
Pick-and-place demo (no gripper: pause + virtual blue box), 3-5 min, see mac/pick_demo.py:
    mjpython mac/mujoco_control.py --pick [--at -0.70,-0.16,0.30] [--turn -90] [--lift 0.15] [--zspeed 0.03] [--cycles 2]
  Enter sends the whole demo trajectory, Space stops it.

The robot hangs on the Jetson: joint angles and commands go through foxglove_bridge (SSH tunnel to port 8765,
see mac/robot_link.py) to ./run_robot.sh on the Jetson.
If the pendant program (External Control) has stopped, the first Enter asks the Jetson to start it (service
/mujoco/start_program) and, once it reports success, the second Enter sends the motion.
The Jetson answers every motion with accepted or REJECTED and the reason.

Nothing moves unless you press Enter. Keep the pendant speed slider low and the e-stop at hand.
"""
import argparse
import contextlib
import queue
import sys
import threading
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

from object_memory import ObjectMemory
from overlay import Overlay
from robot_link import RobotLink
from viewer_pace import pace

SCENE = Path(__file__).resolve().parent.parent / "models" / "ur10_control_scene.xml"

JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
          "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
# bodies/sites whose height is checked before sending (must stay above --zmin)
Z_CHECK = ["forearm_link", "wrist_1_link", "wrist_2_link", "wrist_3_link"]

HAND = ["wrist_1_link", "wrist_2_link", "wrist_3_link"]
HAND_LOW, HAND_RADIUS = 0.30, 0.10  # m
REAL_GROUP = 5  # geom group of the real robot's collision meshes (used for the line of sight)

KEY_ENTER, KEY_KP_ENTER, KEY_SPACE, KEY_GRAVE = 257, 335, 32, 96
GHOST_RGBA = np.array([0.2, 0.9, 0.35, 0.35])
GHOST_BAD_RGBA = np.array([1.0, 0.15, 0.1, 0.45])  # target in collision / too low
PATH_SAMPLES = 40  # points checked along a joint-space move
STALE_S = 0.5
TEXT_PERIOD = 0.2  # s between updates of the text overlay
CHECK_STEP = np.radians(2.0)  # largest joint step between two checked poses of a trajectory

# demo motion: same per-joint frequencies as mujoco_mirror.py --demo
DEMO_OMEGA = 0.3 * np.array([0.5, 0.4, 0.6, 0.7, 0.8, 0.9])  # rad/s
DEMO_RAMP = 3.0  # s, fade in/out so the motion starts and ends at rest
DEMO_DT = 0.2    # s between trajectory points sent to the robot


def demo_trajectory(q0, amp_deg, duration, dt=DEMO_DT):
    """Sine motion around q0 that starts exactly at q0 and ends at rest.
    q(t) = q0 + A * w(t) * sin(omega * t), w = smooth fade in/out."""
    t = np.arange(0.0, duration + 1e-9, dt)
    ramp = min(DEMO_RAMP, duration / 2)
    x = np.clip(np.minimum(t, duration - t) / ramp, 0, 1)
    w = x * x * (3 - 2 * x)  # smoothstep
    amp = np.radians(amp_deg)
    q = q0[None, :] + amp * w[:, None] * np.sin(t[:, None] * DEMO_OMEGA[None, :])
    q[-1] = q0  # w(T) = 0 -> back at the start pose
    return t, q


def interpolate(qs, dt):
    """The motion between the points as the robot runs it (cubic, velocities as in ur_udp_bridge.py).
    Returns (poses at most about CHECK_STEP apart, index of the point each one leads to)."""
    qs = np.asarray(qs)
    v = np.zeros_like(qs)
    v[1:-1] = (qs[2:] - qs[:-2]) / (2 * dt)
    out, index = [qs[0]], [0]
    for i in range(1, len(qs)):
        a, b, va, vb = qs[i - 1], qs[i], v[i - 1] * dt, v[i] * dt
        n = max(1, int(np.ceil(np.max(np.abs(b - a)) / CHECK_STEP)))
        for s in np.arange(1, n + 1) / n:
            out.append((2 * s**3 - 3 * s**2 + 1) * a + (s**3 - 2 * s**2 + s) * va
                       + (3 * s**2 - 2 * s**3) * b + (s**3 - s**2) * vb)
            index.append(i)
    return out, index


class Controller:
    """All model logic (no GUI) so it can be tested headless."""

    def __init__(self, zmin=0.05):
        self.m = mujoco.MjModel.from_xml_path(str(SCENE))
        self.d = mujoco.MjData(self.m)
        m = self.m
        self.real_adr = np.array([m.jnt_qposadr[m.joint("real_" + j).id] for j in JOINTS])
        self.tgt_adr = np.array([m.jnt_qposadr[m.joint("target_" + j).id] for j in JOINTS])
        self.tgt_dof = np.array([m.jnt_dofadr[m.joint("target_" + j).id] for j in JOINTS])
        self.lo = np.array([m.jnt_range[m.joint("target_" + j).id][0] for j in JOINTS])
        self.hi = np.array([m.jnt_range[m.joint("target_" + j).id][1] for j in JOINTS])
        self.tool = m.site("target_tool0").id
        self.mocap_body = m.body("ik_target").id
        self.mocap = m.body_mocapid[self.mocap_body]
        self.zmin = zmin
        self.z_bodies = [m.body("target_" + b).id for b in Z_CHECK]

        # translucent green target robot
        self.ghost_geoms = []
        for g in range(m.ngeom):
            if m.body(m.geom_bodyid[g]).name.startswith("target_") and m.geom_group[g] == 2:
                m.geom_matid[g] = -1
                m.geom_rgba[g] = GHOST_RGBA
                self.ghost_geoms.append(g)

        # collision filtering: only the TARGET robot's collision meshes (group 3) collide,
        # with each other (bit 1) and with workspace obstacles (bit 2, contype=2 in workspace.xml).
        # Adjacent links are excluded automatically (parent/child filter).
        self.n_obstacles = 0
        for g in range(m.ngeom):
            body = m.body(m.geom_bodyid[g]).name
            if m.geom_contype[g] == 2:  # workspace obstacle
                self.n_obstacles += 1
            elif m.geom_group[g] == 3 and body.startswith("target_"):
                m.geom_contype[g], m.geom_conaffinity[g] = 1, 3
            else:
                m.geom_contype[g], m.geom_conaffinity[g] = 0, 0
        for g in range(m.ngeom):
            if m.geom_group[g] == 3 and m.body(m.geom_bodyid[g]).name.startswith("real_"):
                m.geom_group[g] = REAL_GROUP
        # the broad phase filters with per-body bits compiled from the XML: recompute them
        m.body_contype[:] = 0
        m.body_conaffinity[:] = 0
        for g in range(m.ngeom):
            b = m.geom_bodyid[g]
            m.body_contype[b] |= m.geom_contype[g]
            m.body_conaffinity[b] |= m.geom_conaffinity[g]
        self.bad = None

        self.real_q = None
        self.target_q = np.array([0.0, -np.pi / 2, 0.0, -np.pi / 2, 0.0, 0.0])
        self.last_ctrl = None
        self.apply()
        self.snap_marker()

    # -------- state --------
    def apply(self):
        d = self.d
        if self.real_q is not None:
            d.qpos[self.real_adr] = self.real_q
        d.qpos[self.tgt_adr] = self.target_q
        d.ctrl[:] = self.target_q
        self.last_ctrl = d.ctrl.copy()
        mujoco.mj_forward(self.m, d)
        self.color_ghost()

    def color_ghost(self):
        """Ghost turns red when the current target is not allowed."""
        bad = self.check_target()
        if (bad is None) != (self.bad is None):
            self.m.geom_rgba[self.ghost_geoms] = GHOST_RGBA if bad is None else GHOST_BAD_RGBA
        self.bad = bad

    def collisions(self):
        """Colliding (or closer than the obstacle margin) pairs for the current d (after mj_forward)."""
        m, d = self.m, self.d
        out = set()
        for c in d.contact[:d.ncon]:
            if c.dist < c.includemargin:
                a, b = (m.body(m.geom_bodyid[c.geom1]).name, m.body(m.geom_bodyid[c.geom2]).name)
                name = lambda body, g: m.geom(g).name or body if not body.startswith("target_") else body[7:]
                out.add(" / ".join(sorted((name(a, c.geom1), name(b, c.geom2)))))
        return sorted(out)

    @contextlib.contextmanager
    def wall_clearance(self, clearance):
        """Temporarily ask for more clearance to the walls of workspace.xml (None = the normal one)."""
        m = self.m
        geoms = [g for g in range(m.ngeom) if m.geom_contype[g] == 2 and m.geom(g).name.endswith("_wall")]
        keep_geom, keep_body = m.geom_margin.copy(), m.body_margin.copy()
        if clearance is not None:
            m.geom_margin[geoms] = clearance
            m.body_margin[m.geom_bodyid[geoms]] = clearance
        try:
            yield
        finally:
            m.geom_margin[:], m.body_margin[:] = keep_geom, keep_body

    def covers(self, o):
        """The real robot's hand is low over object o: the cameras may measure the robot, not the object."""
        points = [self.d.body("real_" + b).xpos for b in HAND] + [self.d.site("real_tool0").xpos]
        reach = o["length"] / 2 + HAND_RADIUS
        return any(p[2] < HAND_LOW and np.hypot(p[0] - o["x"], p[1] - o["y"]) < reach for p in points)

    def blocks(self, camera, o):
        """The real robot is between the camera and object o (its middle or one of its top corners)."""
        c, s = np.cos(o["yaw"]), np.sin(o["yaw"])
        eye = np.asarray(camera, float)
        groups = np.array([g == REAL_GROUP for g in range(6)], np.uint8)
        for a, b in ((0, 0), (0.5, 0.5), (0.5, -0.5), (-0.5, 0.5), (-0.5, -0.5)):
            along, across = a * o["length"], b * o["width"]
            ray = np.array([o["x"] + c * along - s * across, o["y"] + s * along + c * across, o["z"]]) - eye
            hit = mujoco.mj_ray(self.m, self.d, eye, ray, groups, 1, -1, np.zeros(1, np.int32), None)
            if 0 <= hit < 1:
                return True
        return False

    def hidden(self, camera, o):
        return self.covers(o) or (camera is not None and self.blocks(camera, o))

    def snap_marker(self):
        """Put the IK marker on the target tool flange."""
        d = self.d
        d.mocap_pos[self.mocap] = d.site_xpos[self.tool]
        q = np.zeros(4)
        mujoco.mju_mat2Quat(q, d.site_xmat[self.tool])
        d.mocap_quat[self.mocap] = q

    def reset_target_to_real(self):
        if self.real_q is not None:
            self.target_q = self.real_q.copy()
            self.apply()
            self.snap_marker()

    def sliders_changed(self):
        return np.any(np.abs(self.d.ctrl - self.last_ctrl) > 1e-9)

    def from_sliders(self):
        self.target_q = np.clip(self.d.ctrl.copy(), self.lo, self.hi)
        self.apply()
        self.snap_marker()

    # -------- IK (damped least squares, position + orientation) --------
    def ik(self, iters=20, damping=0.05, max_step=0.1):
        m, d = self.m, self.d
        goal_p = d.mocap_pos[self.mocap].copy()
        goal_q = d.mocap_quat[self.mocap].copy()
        jacp = np.zeros((3, m.nv))
        jacr = np.zeros((3, m.nv))
        q = self.target_q.copy()
        for _ in range(iters):
            d.qpos[self.tgt_adr] = q
            mujoco.mj_kinematics(m, d)
            mujoco.mj_comPos(m, d)
            err_p = goal_p - d.site_xpos[self.tool]
            cur_q = np.zeros(4)
            mujoco.mju_mat2Quat(cur_q, d.site_xmat[self.tool])
            err_r = np.zeros(3)
            mujoco.mju_subQuat(err_r, goal_q, cur_q)  # expressed in the current flange frame
            err_r = d.site_xmat[self.tool].reshape(3, 3) @ err_r  # -> world frame (like jacr)
            err = np.concatenate([err_p, err_r])
            if np.linalg.norm(err_p) < 1e-4 and np.linalg.norm(err_r) < 1e-3:
                break
            mujoco.mj_jacSite(m, d, jacp, jacr, self.tool)
            J = np.vstack([jacp, jacr])[:, self.tgt_dof]
            dq = J.T @ np.linalg.solve(J @ J.T + damping ** 2 * np.eye(6), err)
            n = np.linalg.norm(dq)
            if n > max_step:
                dq *= max_step / n
            q = np.clip(q + dq, self.lo, self.hi)
        self.target_q = q
        d.qpos[self.tgt_adr] = q
        d.ctrl[:] = q
        self.last_ctrl = d.ctrl.copy()
        mujoco.mj_forward(m, d)
        self.color_ghost()
        return float(np.linalg.norm(err_p))

    # -------- safety check before sending --------
    def check_path(self, q_from, q_to, n=PATH_SAMPLES):
        """A single-point trajectory moves on a straight line in joint space: check samples along it."""
        qs = [q_from + (q_to - q_from) * s for s in np.linspace(0, 1, n + 1)[1:]]
        why = self.check_trajectory(qs, label=lambda i: f"{100 * (i + 1) / n:.0f}% of the way")
        return why

    def check_trajectory(self, qs, label=None, dt=DEMO_DT):
        """Run check_target on every point and on the motion between them (restores the target afterwards).
        With `label` the points are already dense and are checked as they are."""
        keep = self.target_q.copy()
        poses, index = (qs, range(len(qs))) if label else interpolate(qs, dt)
        try:
            for i, q in zip(index, poses):
                self.target_q = q
                self.apply()
                why = self.check_target()
                if why:
                    where = label(i) if label else f"point {i} ({i * dt:.1f} s)"
                    return f"{where}: {why}"
            return None
        finally:
            self.target_q = keep
            self.apply()

    def check_target(self):
        d = self.d
        heights = [d.xpos[b][2] for b in self.z_bodies] + [d.site_xpos[self.tool][2]]
        low = min(heights)
        if low < self.zmin:
            return f"target too low: {low * 1000:.0f} mm < zmin {self.zmin * 1000:.0f} mm"
        if np.any(self.target_q < self.lo) or np.any(self.target_q > self.hi):
            return "target outside joint limits"
        hits = self.collisions()
        if hits:
            return "collision: " + ", ".join(hits[:3])
        return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--foxglove", default="ws://127.0.0.1:8765", help="foxglove_bridge on the Jetson (SSH tunnel)")
    ap.add_argument("--zmin", type=float, default=0.05,
                    help="lowest allowed height (m, robot base frame) for wrist/flange in a target")
    ap.add_argument("--demo", action="store_true",
                    help="preview the sine-wave demo around the current pose; Enter sends it to the robot")
    ap.add_argument("--amp", type=float, default=15.0, help="demo amplitude per joint (deg, max 25)")
    ap.add_argument("--duration", type=float, default=30.0, help="demo length (s, 8..120)")
    ap.add_argument("--pick", action="store_true",
                    help="pick-and-place demo (tool straight down, grip = pause); Enter sends it")
    ap.add_argument("--at", default="-0.70,-0.16,0.30",
                    help="pick point A: flange (tool0) position x,y,z in m, robot base frame")
    ap.add_argument("--turn", type=float, default=-90.0, help="base rotation from A to B (deg, -120..120)")
    ap.add_argument("--lift", type=float, default=0.15, help="vertical approach / lift height (m, 0.05..0.6)")
    ap.add_argument("--zspeed", type=float, default=None,
                    help="peak speed of the vertical moves (m/s, 0.01..0.5; default 0.1 pick, 0.3 vision)")
    ap.add_argument("--cycles", type=int, default=2, help="A->B->A cycles (1..3, about 95 s each)")
    ap.add_argument("--speed", type=float, default=None,
                    help="fraction of the bridge joint-speed limit (0.2..0.95; default 0.7 pick, 0.9 vision)")
    ap.add_argument("--vision", action="store_true",
                    help="go above the object found by the Jetson (/objects/detections; tool turned to it) and down to it, stay there")
    ap.add_argument("--hover", type=float, default=0.05, help="vision: lowest flange height above the object top (m, >= 0.03)")
    ap.add_argument("--approach", type=float, default=0.15, help="vision: vertical approach length (m, 0.05..0.4)")
    ap.add_argument("--target", default="mouse", help='vision: class to go to, or "any" (default: mouse)')
    ap.add_argument("--go-back", action="store_true", help="vision: return to the start pose afterwards")
    # "--at -0.70,..." : argparse would take the leading "-" for an option -> glue it to --at
    argv = sys.argv[1:]
    for i in range(len(argv) - 1):
        if argv[i] == "--at":
            argv[i:i + 2] = [f"--at={argv[i + 1]}"]
            break
    args = ap.parse_args(argv)
    if args.speed is None:
        args.speed = 0.9 if args.vision else 0.7
    if args.zspeed is None:
        args.zspeed = 0.3 if args.vision else 0.1
    if not (0.2 <= args.speed <= 0.95 and 0.01 <= args.zspeed <= 0.5):
        ap.error("--speed 0.2..0.95, --zspeed 0.01..0.5 m/s")
    if args.demo + args.pick + args.vision > 1:
        ap.error("use only one of --demo, --pick, --vision")
    if args.vision and not (args.hover >= 0.03 and 0.05 <= args.approach <= 0.4):
        ap.error("--hover >= 0.03 m, --approach 0.05..0.4 m")
    if args.demo and not (0 < args.amp <= 25 and 8 <= args.duration <= 120):
        ap.error("--amp must be in (0, 25] deg and --duration in [8, 120] s")
    if args.pick:
        try:
            pick_at = [float(v) for v in args.at.split(",")]
            assert len(pick_at) == 3
        except (ValueError, AssertionError):
            ap.error("--at must be x,y,z in metres, e.g. -0.70,-0.16,0.30")
        if not (0 < abs(args.turn) <= 120 and 0.05 <= args.lift <= 0.6 and 1 <= args.cycles <= 3):
            ap.error("--turn -120..120 deg (not 0), --lift [0.05,0.6] m, --cycles 1..3")
    plan_mode = args.demo or args.pick or args.vision
    c = Controller(zmin=args.zmin)
    m = c.m
    box_mocap = m.body_mocapid[m.body("demo_box").id]
    pad_mocap = [m.body_mocapid[m.body(n).id] for n in ("demo_pad_a", "demo_pad_b")]
    vis_mocap = m.body_mocapid[m.body("vision_obj").id]
    vis_geom = m.geom("vision_obj").id
    planner = None
    if args.pick or args.vision:
        from pick_demo import DT as PICK_DT, PickPlan
        planner = PickPlan(c, pick_at if args.pick else (0, 0, 0), turn_deg=args.turn, lift=args.lift,
                           cycles=args.cycles, speed=args.speed, cart_speed=args.zspeed)
    stream = None
    if args.vision:
        from object_stream import C920, D435I, ObjectStream
        stream = ObjectStream(args.foxglove)
    obj, obj_t = None, 0.0  # the robot's target object
    target = None  # id of the chosen object (None = any object of the wanted class)
    wanted = args.target.lower()  # class name or "any"
    memory = ObjectMemory()
    listed, listed_t = [], 0.0  # known objects, time of the last message
    picks = queue.Queue()
    if args.vision:
        def read_terminal():  # the viewer window has no text input -> choose the object in the terminal
            for line in sys.stdin:
                picks.put(line.strip())
        threading.Thread(target=read_terminal, daemon=True).start()
        print('choose the target: type a number (list at the top right of the window), a class name or "any", then Return')

    def outline_free(o):
        frame = C920 if o["camera"] == "C920" else D435I
        return frame in stream.cameras and not c.blocks(stream.cameras[frame], o)

    def label(o):
        return f"{o['name']} {o['conf']:.2f}" if o["name"] else "unknown" if o["judged"] else "?"

    def obj_changed(a, b):
        if a is None or b is None:
            return a is not b
        dyaw = abs((a["yaw"] - b["yaw"] + np.pi / 2) % np.pi - np.pi / 2)
        return np.hypot(a["x"] - b["x"], a["y"] - b["y"]) > 0.01 or dyaw > np.radians(5)

    def make_plan(q0, vlimit):
        """Whole demo from q0: dict with dt, qs [N,6], phase names, box poses (pick only)."""
        if args.vision:
            planner.vmax = args.speed * vlimit
            o = dict(obj)
            qs, _, phase = planner.build_point(q0, (o["x"], o["y"]), o["z"], o["yaw"], args.approach, args.hover,
                                               go_back=args.go_back)
            return {"dt": PICK_DT, "qs": qs, "phase": phase, "problem": planner.problem, "obj": o}
        if not args.pick:
            _, qs = demo_trajectory(q0, args.amp, args.duration)
            return {"dt": DEMO_DT, "qs": qs, "phase": None, "problem": None}
        planner.vmax = args.speed * vlimit
        qs, grip, phase = planner.build(q0)
        box_p, box_q, pad_a, pad_b = planner.box_poses(qs, grip)
        return {"dt": PICK_DT, "qs": qs, "phase": phase, "box_p": box_p, "box_q": box_q,
                "pads": (pad_a, pad_b), "problem": planner.problem}
    link = RobotLink(args.foxglove)

    keys = queue.Queue()
    status = {}
    last_rx = None
    note = "waiting for robot data..."
    was_dragging = False
    initialized = False
    ik_err = 0.0
    plan = None          # demo trajectory starting at the real pose (rebuilt while idle)
    plan_t0 = time.time()
    phase_now = "-"
    overlay, texts_t = Overlay(), 0.0

    def on_key(k):
        keys.put(k)

    with mujoco.viewer.launch_passive(c.m, c.d, key_callback=on_key) as viewer:
        viewer.cam.lookat[:] = [-0.3, 0, 0.6]
        viewer.cam.distance = 3.2
        viewer.cam.azimuth = -60
        viewer.cam.elevation = -20

        while viewer.is_running():
            now = time.time()
            q_new, status_new = link.poll()
            if q_new is not None:
                c.real_q = np.array(q_new, dtype=float)
                last_rx = now
            if status_new is not None:
                status = status_new
            answer = link.answer()
            if answer is not None:
                note = answer
                print(note, flush=True)
            if link.stop_failing():
                note = "STOP NOT CONFIRMED by the Jetson: USE THE E-STOP"
            fresh = last_rx is not None and now - last_rx < STALE_S
            while not picks.empty():
                p = picks.get().lower()
                chosen = [o for o in listed if p == str(o["id"])] if now - listed_t < 1.0 else []
                if chosen:
                    target, obj, obj_t = chosen[0]["id"], chosen[0], now
                    note = f"target: #{p} ({obj['x'] * 1000:.0f}, {obj['y'] * 1000:.0f}) mm"
                elif p.isdigit():
                    note = f"no object #{p} (see the list at the top right)"
                elif p:
                    wanted = "any" if p == "all" else p
                    target, obj = None, None
                    note = f"target: {wanted}"
                print(note, flush=True)
            found = stream.poll() if stream else None
            if found is not None:
                renamed = memory.update(found, lambda o: c.hidden(stream.cameras.get(D435I), o), now,
                                        labelled=stream.labelled(), webcam_sees=outline_free,
                                        depth_live=stream.depth_live())
                listed, listed_t = sorted(memory.objects.values(), key=lambda o: o["id"]), now
                target = renamed.get(target, target)
                if obj is not None and obj["id"] in renamed:
                    obj = {**obj, "id": renamed[obj["id"]]}
                keep = target if target is not None else (obj["id"] if obj is not None else None)
                cands = [o for o in listed if target is not None or wanted in ("any", o["name"])]
                best = next((o for o in cands if o["id"] == keep), None)
                if best is None and target is None and cands:
                    best = max(cands, key=lambda o: o["observations"])
                if best is not None:
                    obj, obj_t = best, now
            obj_fresh = obj is not None and now - obj_t < 1.0
            no_object = None
            if args.vision and not obj_fresh:
                no_object = (f"no detections ({stream.note})" if now - listed_t > 1.0 else
                             f"object #{target} not seen (type another number)" if target is not None else
                             "no object on the table" if not listed or wanted == "any" else
                             f"no {wanted} among {len(listed)} object(s)" if stream.labelled() else
                             f'no {wanted}: classifier not running (./run_vision.sh on the Jetson), or type "any"')
            frozen = bool(status.get("frozen"))

            with viewer.lock():
                if fresh and not initialized:
                    c.reset_target_to_real()
                    initialized = True
                    note = ("DEMO preview from current pose: Enter = play on robot" if plan_mode else
                            "ready: move sliders or drag the orange ball, Enter = send")

                pert = viewer.perturb
                dragging = bool(pert.active) and pert.select == c.mocap_body
                busy = status.get("goal") in ("accepted", "executing") or link.waiting()
                if args.vision:
                    shown = plan["obj"] if (busy and plan is not None) else (obj if obj_fresh else None)
                    # boxes of the measured size: pink = target, grey = the other objects
                    if shown is None:
                        c.d.mocap_pos[vis_mocap] = [0, 0, -5]
                    else:
                        m.geom_rgba[vis_geom][3] = 0.4 if shown["hidden"] else 0.85
                        m.geom_size[vis_geom] = [shown["length"] / 2, shown["width"] / 2, shown["z"] / 2]
                        c.d.mocap_pos[vis_mocap] = [shown["x"], shown["y"], shown["z"] / 2]
                        c.d.mocap_quat[vis_mocap] = [np.cos(shown["yaw"] / 2), 0, 0, np.sin(shown["yaw"] / 2)]
                    others = [o for o in listed
                              if now - listed_t < 1.0 and (shown is None or o["id"] != shown["id"])]
                    scn = viewer.user_scn
                    scn.ngeom = min(len(others), scn.maxgeom)
                    for g, o in zip(scn.geoms, others):
                        cs, sn = np.cos(o["yaw"]), np.sin(o["yaw"])
                        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_BOX,
                                            np.array([o["length"], o["width"], o["z"]]) / 2,
                                            np.array([o["x"], o["y"], o["z"] / 2]),
                                            np.array([cs, -sn, 0, sn, cs, 0, 0, 0, 1.0]),
                                            np.array([0.6, 0.6, 0.65, 0.3 if o["hidden"] else 0.8], np.float32))
                    if not busy and not obj_fresh:
                        plan = None
                        if c.real_q is not None:
                            c.target_q = c.real_q.copy()
                if plan_mode:
                    can_plan = c.real_q is not None and (not args.vision or obj_fresh)
                    if can_plan and (plan is None or not busy):
                        # follow the real robot (and the object) while idle; freeze the plan while it plays
                        if (plan is None or np.max(np.abs(c.real_q - plan["qs"][0])) > np.radians(0.5)
                                or (args.vision and obj_changed(obj, plan.get("obj")))):
                            plan = make_plan(c.real_q.copy(), status.get("max_joint_vel", 0.26))
                            plan_t0 = now
                    if plan is not None:
                        # preview: play the plan in a loop (in sync with the robot after Enter)
                        qs, dt = plan["qs"], plan["dt"]
                        x = ((now - plan_t0) % ((len(qs) - 1) * dt)) / dt
                        i = min(int(x), len(qs) - 2)
                        c.target_q = qs[i] + (qs[i + 1] - qs[i]) * (x - i)
                        if args.vision:
                            phase_now = plan["phase"][i]
                        if args.pick:
                            c.d.mocap_pos[box_mocap] = plan["box_p"][i]
                            c.d.mocap_quat[box_mocap] = plan["box_q"][i]
                            for k in range(2):
                                c.d.mocap_pos[pad_mocap[k]] = plan["pads"][k]
                            phase_now = plan["phase"][i]
                    c.apply()
                elif c.sliders_changed():
                    c.from_sliders()
                elif dragging:
                    mujoco.mjv_applyPerturbPose(c.m, c.d, pert, 1)
                    ik_err = c.ik()
                else:
                    if was_dragging:
                        c.snap_marker()  # show where the robot can actually reach
                    c.apply()
                was_dragging = dragging

                while not keys.empty():
                    k = keys.get()
                    if k == KEY_SPACE:
                        lost = link.send({"cmd": "stop"})
                        note = f"STOP NOT SENT: USE THE E-STOP ({lost})" if lost else "STOP sent"
                    elif k == KEY_GRAVE and not plan_mode:
                        c.reset_target_to_real()
                        note = "target reset to real pose"
                    elif k in (KEY_ENTER, KEY_KP_ENTER) and plan_mode:
                        problem = None
                        if not fresh:
                            problem = "no live robot data"
                        elif frozen:
                            problem = "robot data frozen (brakes on? driver lost RTDE -> ./restart_robot.sh)"
                        elif status.get("require_program", True) and status.get("program_running") is not True:
                            problem = (link.start_program()
                                       or "pendant program stopped -> asking the Jetson to start it ...")
                        elif busy:
                            problem = "robot is still moving (Space = stop)"
                        elif args.vision and not obj_fresh:
                            problem = no_object
                        if problem is None:
                            limit = status.get("max_joint_vel", 0.26)
                            new = make_plan(c.real_q.copy(), limit)  # must start exactly at the real pose
                            qs, dt = new["qs"], new["dt"]
                            vmax = np.max(np.abs(np.diff(qs, axis=0))) / dt
                            if new["problem"]:
                                problem = new["problem"]
                            elif vmax > 0.95 * limit:
                                problem = (f"demo peak {np.degrees(vmax):.1f} deg/s > limit "
                                           f"{np.degrees(limit):.1f} deg/s: use a smaller --amp / --speed")
                            else:
                                problem = c.check_trajectory(qs, dt=dt)
                        if problem is None:
                            problem = link.send({"cmd": "traj", "dt": dt, "points": np.round(qs, 5).tolist()})
                        if problem:
                            note = problem if problem.startswith("pendant program") else "NOT sent: " + problem
                        else:
                            plan, plan_t0 = new, now  # preview in sync with the robot
                            note = (f"demo sent: {(len(qs) - 1) * dt:.0f} s, "
                                    f"peak {np.degrees(vmax):.1f} deg/s, waiting for the answer ...")
                    elif k in (KEY_ENTER, KEY_KP_ENTER):
                        problem = None
                        if not fresh:
                            problem = "no live robot data"
                        elif frozen:
                            problem = "robot data frozen (brakes on? driver lost RTDE -> ./restart_robot.sh)"
                        elif status.get("require_program", True) and status.get("program_running") is not True:
                            problem = (link.start_program()
                                       or "pendant program stopped -> asking the Jetson to start it ...")
                        else:
                            problem = c.check_path(c.real_q, c.target_q)
                        if problem is None and np.max(np.abs(c.target_q - c.real_q)) < np.radians(0.2):
                            problem = "target equals current pose"
                        if problem is None:
                            problem = link.send({"cmd": "move", "q": c.target_q.tolist()})
                        if problem:
                            note = problem if problem.startswith("pendant program") else "NOT sent: " + problem
                        else:
                            note = "move sent, waiting for the answer ..."

            viewer.sync()

            if now - texts_t >= TEXT_PERIOD:
                texts_t = now
                dq = (np.degrees(c.target_q - c.real_q) if c.real_q is not None else np.zeros(6))
                tcp = c.d.site_xpos[c.tool] * 1000
                prog = status.get("program_running")
                overlay.show(viewer, [
                    (mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                     "robot\nprogram\nbridge\ngoal\n\ntarget TCP mm\ntarget - real deg\n" + ("IK error mm\n" if was_dragging else "") + "\n",
                     f"{('FROZEN - ./restart_robot.sh' if frozen else 'LIVE') if fresh else 'NO DATA - ' + link.note}\n"
                     f"{'RUNNING' if prog else ('stopped' if prog is False else 'unknown')}\n"
                     f"{status.get('msg', '-')}\n{status.get('goal', '-')}\n\n"
                     f"({tcp[0]:.0f}, {tcp[1]:.0f}, {tcp[2]:.0f})\n"
                     f"{' '.join(f'{x:+.1f}' for x in dq)}\n"
                     + (f"{ik_err * 1000:.1f}\n" if was_dragging else "") + f"\n{note}"),
                    (mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT,
                     "DEMO\nEnter\nSpace", f"+/-{args.amp:.0f} deg, {args.duration:.0f} s around current pose\n"
                     "play demo on robot\nSTOP") if args.demo else
                    (mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT,
                     "PICK DEMO\nlength\nnow\nEnter\nSpace",
                     f"A {args.at}  turn {args.turn:.0f} deg  x{args.cycles}\n"
                     f"{(len(plan['qs']) - 1) * plan['dt'] / 60:.1f} min\n{phase_now}\n"
                     "play demo on robot\nSTOP") if args.pick and plan is not None else
                    (mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT,
                     "VISION\nobject\nmotion\nnow\nEnter\nSpace",
                     "\n" + (f"#{obj['id']} {label(obj)}  ({obj['x'] * 1000:.0f}, {obj['y'] * 1000:.0f}) mm  h {obj['z'] * 1000:.0f}  "
                      f"{np.degrees(obj['yaw']):.0f} deg  "
                      + (f"hidden {now - obj['seen']:.0f} s" if obj["hidden"] else f"{obj['source']} only" if obj["source"] != "depth" else f"{obj['views']} cam") if obj_fresh else no_object) + "\n"
                     + (f"{(len(plan['qs']) - 1) * plan['dt']:.0f} s, hover {args.hover * 1000:.0f} mm\n{phase_now}\n"
                        if plan is not None else "-\n-\n")
                     + "go above it and point\nSTOP") if args.vision else
                    (mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT,
                     "Enter\nSpace\n`\ndouble-click ball\nCtrl + right-drag\nCtrl + left-drag", "send target\nSTOP\ntarget = real\nselect IK target\nmove (+Shift: horizontal)\nrotate"),
                ] + ([(mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPRIGHT,
                       "\n".join(["type in terminal"] + [f"#{o['id']}" for o in listed if now - listed_t < 1.0]),
                       "\n".join([f"target: {wanted if target is None else f'#{target}'}"]
                                 + [("> " if obj_fresh and o["id"] == obj["id"] else "")
                                    + f"{label(o)}  ({o['x'] * 1000:.0f}, {o['y'] * 1000:.0f})  {o['length'] * 1000:.0f}x"
                                    f"{o['width'] * 1000:.0f}x{o['z'] * 1000:.0f} mm" + (" hidden" if o["hidden"] else "") for o in listed
                                    if now - listed_t < 1.0]))] if args.vision else []))
            pace(viewer, now)


if __name__ == "__main__":
    main()
