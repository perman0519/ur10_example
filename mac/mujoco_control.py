"""Control the real UR10 from MuJoCo (macOS).

    mjpython mac/mujoco_control.py

Scene: solid robot = real robot (live), translucent green robot = target.
Set the target with either
  * sliders   : right panel -> Control (pan, lift, elbow, wrist1-3)
  * IK drag   : double-click the orange ball (select), then Ctrl + right-drag = move (+Shift: horizontal),
                Ctrl + left-drag = rotate
Keys
  Enter : send target to the robot (moves slowly, time-scaled in the Docker bridge)
  Space : STOP (cancel the running move, robot holds position)
  `     : reset target to the current real pose  (backtick, left of 1)

Demo mode (sine-wave motion around the CURRENT pose, previewed by the green robot):
    mjpython mac/mujoco_control.py --demo [--amp 15] [--duration 30]
Pick-and-place demo (no gripper: pause + virtual blue box), 3-5 min, see mac/pick_demo.py:
    mjpython mac/mujoco_control.py --pick [--at -0.70,-0.16,0.30] [--turn 90] [--lift 0.15] [--zspeed 0.03] [--cycles 2]
  Enter sends the whole demo trajectory, Space stops it.

Nothing moves unless you press Enter. Keep the pendant speed slider low and the e-stop at hand.
"""
import argparse
import json
import queue
import socket
import sys
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

SCENE = Path(__file__).resolve().parent.parent / "models" / "ur10_control_scene.xml"
JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
          "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
# bodies/sites whose height is checked before sending (must stay above --zmin)
Z_CHECK = ["forearm_link", "wrist_1_link", "wrist_2_link", "wrist_3_link"]

KEY_ENTER, KEY_KP_ENTER, KEY_SPACE, KEY_GRAVE = 257, 335, 32, 96
GHOST_RGBA = np.array([0.2, 0.9, 0.35, 0.35])
GHOST_BAD_RGBA = np.array([1.0, 0.15, 0.1, 0.45])  # target in collision / too low
PATH_SAMPLES = 40  # points checked along a joint-space move
STALE_S = 0.5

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
        """Run check_target on every point (restores the target afterwards)."""
        keep = self.target_q.copy()
        try:
            for i, q in enumerate(qs):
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
    ap.add_argument("--port", type=int, default=9870, help="UDP port for joint states from the bridge")
    ap.add_argument("--cmd", default="127.0.0.1:9871", help="bridge command address")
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
    ap.add_argument("--turn", type=float, default=90.0, help="base rotation from A to B (deg, max 120)")
    ap.add_argument("--lift", type=float, default=0.15, help="vertical approach / lift height (m, 0.05..0.6)")
    ap.add_argument("--zspeed", type=float, default=0.03, help="peak speed of the vertical moves (m/s, 0.01..0.1)")
    ap.add_argument("--cycles", type=int, default=2, help="A->B->A cycles (1..3, about 95 s each)")
    ap.add_argument("--speed", type=float, default=0.7, help="fraction of the bridge joint-speed limit (0.2..0.9)")
    # "--at -0.70,..." : argparse would take the leading "-" for an option -> glue it to --at
    argv = sys.argv[1:]
    for i in range(len(argv) - 1):
        if argv[i] == "--at":
            argv[i:i + 2] = [f"--at={argv[i + 1]}"]
            break
    args = ap.parse_args(argv)
    if args.demo and args.pick:
        ap.error("use either --demo or --pick")
    if args.demo and not (0 < args.amp <= 25 and 8 <= args.duration <= 120):
        ap.error("--amp must be in (0, 25] deg and --duration in [8, 120] s")
    if args.pick:
        try:
            pick_at = [float(v) for v in args.at.split(",")]
            assert len(pick_at) == 3
        except (ValueError, AssertionError):
            ap.error("--at must be x,y,z in metres, e.g. -0.70,-0.16,0.30")
        if not (0 < abs(args.turn) <= 120 and 0.05 <= args.lift <= 0.6 and 0.01 <= args.zspeed <= 0.1 and 1 <= args.cycles <= 3
                and 0.2 <= args.speed <= 0.9):
            ap.error("--turn (0,120] deg, --lift [0.05,0.6] m, --zspeed [0.01,0.1] m/s, --cycles 1..3, --speed [0.2,0.9]")
    plan_mode = args.demo or args.pick
    cmd_host, cmd_port = args.cmd.split(":")
    cmd_addr = (cmd_host, int(cmd_port))

    c = Controller(zmin=args.zmin)
    m = c.m
    box_mocap = m.body_mocapid[m.body("demo_box").id]
    pad_mocap = [m.body_mocapid[m.body(n).id] for n in ("demo_pad_a", "demo_pad_b")]
    planner = None
    if args.pick:
        from pick_demo import DT as PICK_DT, PickPlan
        planner = PickPlan(c, pick_at, turn_deg=args.turn, lift=args.lift, cycles=args.cycles,
                           speed=args.speed, cart_speed=args.zspeed)

    def make_plan(q0, vlimit):
        """Whole demo from q0: dict with dt, qs [N,6], phase names, box poses (pick only)."""
        if not args.pick:
            _, qs = demo_trajectory(q0, args.amp, args.duration)
            return {"dt": DEMO_DT, "qs": qs, "phase": None, "problem": None}
        planner.vmax = args.speed * vlimit
        qs, grip, phase = planner.build(q0)
        box_p, box_q, pad_a, pad_b = planner.box_poses(qs, grip)
        return {"dt": PICK_DT, "qs": qs, "phase": phase, "box_p": box_p, "box_q": box_q,
                "pads": (pad_a, pad_b), "problem": planner.problem}
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("0.0.0.0", args.port))
    rx.setblocking(False)
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    # macOS limits a UDP datagram to the send buffer size (9216 B by default); demo trajectories are bigger
    tx.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 65536)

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
    sent_at = 0.0        # bridge status arrives at 2 Hz; treat the robot as busy right after sending

    def on_key(k):
        keys.put(k)

    with mujoco.viewer.launch_passive(c.m, c.d, key_callback=on_key) as viewer:
        viewer.cam.lookat[:] = [-0.3, 0, 0.6]
        viewer.cam.distance = 3.2
        viewer.cam.azimuth = -60
        viewer.cam.elevation = -20

        while viewer.is_running():
            now = time.time()
            while True:
                try:
                    pkt, _ = rx.recvfrom(8192)
                except BlockingIOError:
                    break
                msg = json.loads(pkt)
                if "q" in msg:
                    c.real_q = np.array(msg["q"], dtype=float)
                    last_rx = now
                elif "status" in msg:
                    status = msg["status"]
            fresh = last_rx is not None and now - last_rx < STALE_S
            frozen = bool(status.get("frozen"))

            with viewer.lock():
                if fresh and not initialized:
                    c.reset_target_to_real()
                    initialized = True
                    note = ("DEMO preview from current pose: Enter = play on robot" if plan_mode else
                            "ready: move sliders or drag the orange ball, Enter = send")

                pert = viewer.perturb
                dragging = bool(pert.active) and pert.select == c.mocap_body
                busy = status.get("goal") in ("accepted", "executing") or now - sent_at < 1.5
                if plan_mode:
                    if c.real_q is not None and (plan is None or not busy):
                        # follow the real robot while idle; freeze the plan while it plays
                        if plan is None or np.max(np.abs(c.real_q - plan["qs"][0])) > np.radians(0.5):
                            plan = make_plan(c.real_q.copy(), status.get("max_joint_vel", 0.26))
                            plan_t0 = now
                    if plan is not None:
                        # preview: play the plan in a loop (in sync with the robot after Enter)
                        qs, dt = plan["qs"], plan["dt"]
                        x = ((now - plan_t0) % ((len(qs) - 1) * dt)) / dt
                        i = min(int(x), len(qs) - 2)
                        c.target_q = qs[i] + (qs[i + 1] - qs[i]) * (x - i)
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
                        tx.sendto(json.dumps({"cmd": "stop"}).encode(), cmd_addr)
                        note = "STOP sent"
                    elif k == KEY_GRAVE and not plan_mode:
                        c.reset_target_to_real()
                        note = "target reset to real pose"
                    elif k in (KEY_ENTER, KEY_KP_ENTER) and plan_mode:
                        problem = None
                        if not fresh:
                            problem = "no live robot data"
                        elif frozen:
                            problem = "robot data frozen (brakes on? driver lost RTDE -> docker compose restart)"
                        elif status.get("require_program", True) and status.get("program_running") is not True:
                            problem = "External Control program is not running (pendant: Play)"
                        elif busy:
                            problem = "robot is still moving (Space = stop)"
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
                        if problem:
                            note = "NOT sent: " + problem
                        else:
                            plan, plan_t0 = new, now  # preview in sync with the robot
                            pkt = json.dumps({"cmd": "traj", "dt": dt,
                                              "points": np.round(qs, 5).tolist()}).encode()
                            tx.sendto(pkt, cmd_addr)
                            sent_at = now
                            note = (f"demo sent ({len(pkt) / 1000:.0f} kB): {(len(qs) - 1) * dt:.0f} s, "
                                    f"peak {np.degrees(vmax):.1f} deg/s")
                    elif k in (KEY_ENTER, KEY_KP_ENTER):
                        problem = None
                        if not fresh:
                            problem = "no live robot data"
                        elif frozen:
                            problem = "robot data frozen (brakes on? driver lost RTDE -> docker compose restart)"
                        elif status.get("require_program", True) and status.get("program_running") is not True:
                            problem = "External Control program is not running (pendant: Play)"
                        else:
                            problem = c.check_path(c.real_q, c.target_q)
                        if problem is None and np.max(np.abs(c.target_q - c.real_q)) < np.radians(0.2):
                            problem = "target equals current pose"
                        if problem:
                            note = "NOT sent: " + problem
                        else:
                            tx.sendto(json.dumps({"cmd": "move", "q": c.target_q.tolist()}).encode(), cmd_addr)
                            note = "move sent"

            viewer.sync()

            dq = (np.degrees(c.target_q - c.real_q) if c.real_q is not None else np.zeros(6))
            tcp = c.d.site_xpos[c.tool] * 1000
            prog = status.get("program_running")
            viewer.set_texts([
                (mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                 "robot\nprogram\nbridge\ngoal\n\ntarget TCP mm\ntarget - real deg\n" + ("IK error mm\n" if was_dragging else "") + "\n",
                 f"{('FROZEN - docker compose restart?' if frozen else 'LIVE') if fresh else 'NO DATA'}\n"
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
                 "Enter\nSpace\n`\ndouble-click ball\nCtrl + right-drag\nCtrl + left-drag", "send target\nSTOP\ntarget = real\nselect IK target\nmove (+Shift: horizontal)\nrotate"),
            ])
            time.sleep(1 / 60)


if __name__ == "__main__":
    main()
