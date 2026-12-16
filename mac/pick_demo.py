"""Pick-and-place demo trajectory (no gripper: the "grip" is a pause + a virtual box in MuJoCo).

One pick-and-place, tool pointing straight down the whole time:
    above A -> straight down to A -> grip (pause) -> straight up -> turn the base +TURN deg
    -> straight down to B -> release (pause) -> straight up
B is A rotated by TURN about the base z axis, so the object turns TURN deg with it.
A cycle is A->B then B->A (the box ends where it started). The full demo is
    current pose -> above A -> CYCLES cycles -> back to the current pose.

All timing uses smoothstep profiles that start and end at rest; speeds are set from the
bridge joint-speed limit (115 deg/s): with the defaults 3 cycles take about 1 minute.
"""
import mujoco
import numpy as np

DT = 0.4          # s between trajectory points (bridge accepts 0.02..0.5)
GRIP_PAUSE = 2.0  # s pause at the bottom ("grip" / "release")
CART_SPEED = 0.03  # m/s default peak speed of the vertical moves
WALL_CLEARANCE = 0.06  # m preferred distance to the walls (leaves stick out ~5 cm); the hard limit stays 3 cm
APPROACHES = (0.12, 0.09, 0.07, 0.05, 0.03, 0.02)  # m lower approaches tried when the requested one folds the arm too far
MAX_SECONDS = 350.0  # bridge limit is 360 s (and one UDP packet must hold the whole demo)


def smooth(n):
    """n+1 samples of smoothstep from 0 to 1."""
    x = np.linspace(0.0, 1.0, n + 1)
    return x * x * (3 - 2 * x)


def tool_down_seed(pan):
    """Elbow-up, tool-down configuration; tool0 z axis points to -z (world)."""
    return np.array([pan, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])


def tool_down_seed_flipped(pan):
    """Same tool position with the base turned half a turn: the elbow leans to the opposite side."""
    return np.array([pan + np.pi, -np.pi / 2, -np.pi / 2, -np.pi / 2, np.pi / 2, 0.0])


ROUTES = ("direct", "turn first", "fold first")  # order of the base turn and the other joints
BACK = {"direct": "direct", "turn first": "fold first", "fold first": "turn first"}


class PickPlan:
    def __init__(self, c, pick, turn_deg=90.0, lift=0.15, cycles=3, speed=0.7, vlimit=0.26,
                 cart_speed=CART_SPEED):
        """c: mujoco_control.Controller (used for IK + checks), pick: (x, y, z) of tool0 at A [m]."""
        self.c = c
        self.pick = np.asarray(pick, float)
        self.turn = np.radians(turn_deg)
        self.lift = lift
        self.cycles = cycles
        self.vmax = speed * vlimit  # joint speed the moves are planned for (rad/s)
        self.cart_speed = cart_speed
        self.problem = None

    # ---------- IK on the target robot, orientation fixed ----------
    def ik(self, q_seed, pos, rot, iters=60):
        c, m, d = self.c, self.c.m, self.c.d
        jacp, jacr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        q = q_seed.copy()
        goal_q = np.zeros(4)
        mujoco.mju_mat2Quat(goal_q, rot.flatten())
        for _ in range(iters):
            d.qpos[c.tgt_adr] = q
            mujoco.mj_kinematics(m, d)
            mujoco.mj_comPos(m, d)
            err_p = pos - d.site_xpos[c.tool]
            cur = np.zeros(4)
            mujoco.mju_mat2Quat(cur, d.site_xmat[c.tool])
            err_r = np.zeros(3)
            mujoco.mju_subQuat(err_r, goal_q, cur)
            err_r = d.site_xmat[c.tool].reshape(3, 3) @ err_r
            if np.linalg.norm(err_p) < 2e-5 and np.linalg.norm(err_r) < 2e-4:
                break
            mujoco.mj_jacSite(m, d, jacp, jacr, c.tool)
            J = np.vstack([jacp, jacr])[:, c.tgt_dof]
            dq = J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), np.concatenate([err_p, err_r]))
            q = q + np.clip(dq, -0.2, 0.2)
        return q, float(np.linalg.norm(err_p))

    def fk(self, q):
        c = self.c
        c.d.qpos[c.tgt_adr] = q
        mujoco.mj_kinematics(c.m, c.d)
        return c.d.site_xpos[c.tool].copy(), c.d.site_xmat[c.tool].reshape(3, 3).copy()

    def seeds(self, pan, q_start):
        """Both arm configurations, the one needing the smallest base turn first."""
        out = [f(pan + k * 2 * np.pi) for f in (tool_down_seed, tool_down_seed_flipped) for k in (-1, 0, 1)]
        out = [q for q in out if abs(q[0]) < 2 * np.pi]
        return sorted(out, key=lambda q: abs(q[0] - q_start[0]))[:3]

    @staticmethod
    def unwind(q, q_start):
        """Same pose with each wrist joint within half a turn of q_start."""
        q = q.copy()
        q[3:] -= 2 * np.pi * np.round((q[3:] - q_start[3:]) / (2 * np.pi))
        return q

    def best(self, options):
        """First option that passes the checks with WALL_CLEARANCE, else with the normal clearance.
        If none passes, returns the first one and leaves its reason in self.problem."""
        plans, reason = [], None
        for clearance in (WALL_CLEARANCE, None):
            for i, option in enumerate(options):
                if i == len(plans):
                    self.problem = None
                    plans.append((option(), self.problem))
                plan, problem = plans[i]
                if problem is None:
                    with self.c.wall_clearance(clearance):
                        problem = self.c.check_trajectory(plan[0], dt=DT)
                if problem is None:
                    self.problem = None
                    return plan
                if clearance is None and reason is None:
                    reason = problem
        self.problem = f"{reason} (none of {len(options)} paths is clear)"
        return plans[0][0]

    # ---------- segments ----------
    def joint_move(self, q0, q1):
        dq = np.max(np.abs(q1 - q0))
        T = max(0.8, 1.5 * dq / self.vmax)  # smoothstep peak speed = 1.5 x average
        s = smooth(max(2, int(np.ceil(T / DT))))[1:]
        return [q0 + (q1 - q0) * x for x in s]

    def travel(self, q0, q1, route):
        """Joint move; "turn first" / "fold first" keep the arm from folding while it faces the wall."""
        if route == "direct":
            return self.joint_move(q0, q1)
        mid = np.r_[q1[0], q0[1:]] if route == "turn first" else np.r_[q0[0], q1[1:]]
        return self.joint_move(q0, mid) + self.joint_move(mid, q1)

    def vertical(self, q0, dz):
        """Straight vertical line of the flange, orientation held, starting at q0."""
        p0, R = self.fk(q0)
        T = max(0.8, 1.5 * abs(dz) / self.cart_speed)
        out, q = [], q0
        for x in smooth(max(2, int(np.ceil(T / DT))))[1:]:
            q, err = self.ik(q, p0 + np.array([0, 0, dz * x]), R)
            if err > 1e-3 and self.problem is None:
                self.problem = f"IK failed on vertical move ({err * 1000:.1f} mm)"
            out.append(q)
        return out

    def pause(self, q, T=GRIP_PAUSE):
        return [q.copy() for _ in range(int(round(T / DT)))]

    # ---------- whole demo ----------
    def build(self, q_start):
        """Returns (qs [N,6], grip [N] bool: box carried by the tool, phase [N] str)."""
        pan_a = np.arctan2(-self.pick[1], -self.pick[0])  # pan=0 reaches along -x
        return self.best([lambda seed=seed, route=route: self.build_with(q_start, seed, route)
                          for seed in self.seeds(pan_a, q_start) for route in ROUTES])

    def build_with(self, q_start, seed, route):
        _, R_down = self.fk(seed)
        above_a = self.pick + [0, 0, self.lift]
        q_above_a, err = self.ik(seed, above_a, R_down, iters=200)
        q_above_a = self.unwind(q_above_a, q_start)
        if err > 1e-3:
            self.problem = f"pick point not reachable ({err * 1000:.0f} mm off)"

        qs, grip, phase = [q_start.copy()], [False], ["start"]

        def add(points, g, name):
            qs.extend(points)
            grip.extend([g] * len(points))
            phase.extend([name] * len(points))

        add(self.travel(q_start, q_above_a, route), False, "to start of pick")
        turn = np.array([self.turn, 0, 0, 0, 0, 0])
        for k in range(self.cycles):
            for src, dst, sign in (("A", "B", 1), ("B", "A", -1)):
                tag = f"cycle {k + 1}/{self.cycles}"
                add(self.vertical(qs[-1], -self.lift), False, f"{tag}: down to {src}")
                add(self.pause(qs[-1]), False, f"{tag}: grip at {src}")
                add(self.vertical(qs[-1], self.lift), True, f"{tag}: lift")
                # pure base rotation: height and tool-down orientation stay exactly the same
                add(self.joint_move(qs[-1], qs[-1] + sign * turn), True, f"{tag}: turn {src}->{dst}")
                add(self.vertical(qs[-1], -self.lift), True, f"{tag}: down to {dst}")
                add(self.pause(qs[-1]), False, f"{tag}: release at {dst}")
                add(self.vertical(qs[-1], self.lift), False, f"{tag}: lift")
        add(self.travel(qs[-1], q_start, BACK[route]), False, "return")
        add(self.pause(q_start, 1.0), False, "done")  # end at rest
        T = (len(qs) - 1) * DT
        if T > MAX_SECONDS and self.problem is None:
            self.problem = f"demo is {T:.0f} s > {MAX_SECONDS:.0f} s: fewer --cycles, higher --zspeed / --speed"
        return np.array(qs), np.array(grip), phase

    def box_poses(self, qs, grip, half=0.04):
        """Virtual box (centre, quat) for every point: hangs under the flange while carried,
        otherwise stays where it was put down. Also returns the two pad positions (A, B)."""
        pos, quat = np.zeros((len(qs), 3)), np.zeros((len(qs), 4))
        first = int(np.argmax(grip))  # first carried point: box starts there
        p, R = self.fk(qs[first])
        cur_p, cur_q = p + R[:, 2] * half, np.zeros(4)
        mujoco.mju_mat2Quat(cur_q, R.flatten())
        for i, (q, g) in enumerate(zip(qs, grip)):
            if g:
                p, R = self.fk(q)
                cur_p = p + R[:, 2] * half  # tool z points down into the box
                cur_q = np.zeros(4)
                mujoco.mju_mat2Quat(cur_q, R.flatten())
            pos[i], quat[i] = cur_p, cur_q
        bottom = max(self.pick[2] - 2 * half, 0.0045)  # keep the pads visible above the floor (z=0)
        rz = np.array([[np.cos(self.turn), -np.sin(self.turn)], [np.sin(self.turn), np.cos(self.turn)]])
        pad_a = np.array([self.pick[0], self.pick[1], bottom - 0.004])
        pad_b = np.array([*(rz @ self.pick[:2]), bottom - 0.004])
        return pos, quat, pad_a, pad_b

    def build_point(self, q_start, xy, top_z, yaw, approach=0.15, hover=0.05, go_back=False):
        """Vision demo ("point at it", no gripper): go above the object with the tool turned to the
        object's long side, straight down to `hover` above its top and stay there (go_back=True: pause,
        straight up and back to q_start). Returns (qs, grip, phase) like build().
        Close to the base a high approach folds the elbow back into the wall: lower approaches and the
        flipped arm and other joint orders are tried until the whole path is clear."""
        heights = [approach] + [a for a in APPROACHES if a < approach]
        seeds, reason = [], None
        for seed in self.seeds(np.arctan2(-xy[1], -xy[0]), q_start):
            q, err = self.ik(seed, np.array([*xy, top_z + hover]), self.fk(seed)[1], iters=200)
            why = f"not reachable ({err * 1000:.0f} mm off)" if err > 1e-3 else self.c.check_trajectory([q], dt=DT)
            if why is None:
                seeds.append(seed)
            reason = reason or why
        if not seeds:
            self.problem = "no arm pose fits at the object: " + reason.split(": ", 1)[-1]
            return np.array([q_start, q_start]), np.array([False, False]), ["start", "done"]
        return self.best([lambda seed=seed, route=route, a=a:
                          self.build_point_with(q_start, seed, route, xy, top_z, yaw, a, hover, go_back)
                          for seed in seeds
                          for route in ROUTES for a in heights])

    def build_point_with(self, q_start, q_seed, route, xy, top_z, yaw, approach, hover, go_back):
        x, y = xy
        _, R_seed = self.fk(q_seed)
        # turn the tool about the vertical so its x axis follows the object's long side; a rectangle
        # looks the same every 180 deg -> take the smaller of the two wrist turns
        d = (yaw - np.arctan2(R_seed[1, 0], R_seed[0, 0]) + np.pi / 2) % np.pi - np.pi / 2
        c, s = np.cos(d), np.sin(d)
        R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ R_seed
        above = np.array([x, y, top_z + hover + approach])
        best = None
        for sign in (1, -1):  # wrist_3 turns the tool about the vertical; try both directions as a seed
            q0 = q_seed.copy()
            q0[5] += sign * d
            q, err = self.ik(q0, above, R, iters=200)
            if best is None or err < best[1]:
                best = (q, err)
        q_above, err = best
        q_above = self.unwind(q_above, q_start)
        if err > 1e-3:
            self.problem = f"object not reachable ({err * 1000:.0f} mm off)"
        qs, grip, phase = [q_start.copy()], [False], ["start"]

        def add(points, name):
            qs.extend(points)
            grip.extend([False] * len(points))
            phase.extend([name] * len(points))

        # starting low (e.g. still down at the last object): straight up first, so the move to the next
        # object does not sweep across the table at object height
        rise = above[2] - self.fk(q_start)[0][2]
        if rise > 0.01:
            add(self.vertical(q_start, rise), "up first")
        move = self.travel(qs[-1], q_above, route)
        low = min(self.fk(q)[0][2] for q in move)
        if low < above[2] - 0.02 and self.problem is None:
            self.problem = f"tool would sweep {1000 * (above[2] - low):.0f} mm below the approach height"
        add(move, "to above object")
        add(self.vertical(qs[-1], -approach), "down")
        if go_back:
            add(self.pause(qs[-1], 0.8), "pointing")
            add(self.vertical(qs[-1], approach), "up")
            add(self.travel(qs[-1], q_start, BACK[route]), "return")
        add(self.pause(qs[-1], 0.4), "done")  # end at rest
        return np.array(qs), np.array(grip), phase
