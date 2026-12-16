"""Base coordinates in metres, optical coordinates right/down/forward."""

import json, sys
from pathlib import Path
from collections import deque
import numpy as np
import cv2
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "linux"))
from vision_aruco import DICT
from vision_yolo import HEIGHTS, DEFAULT_HEIGHT, object_pose, project
from calibrate_extrinsic import pixel_to_table

CFG = json.loads(Path(__file__).with_name("setup.json").read_text())


def markers(frame, K, D):
    ar = cv2.aruco
    if hasattr(ar, "ArucoDetector"):
        params = ar.DetectorParameters()
        params.cornerRefinementMethod = ar.CORNER_REFINE_SUBPIX
        corners, ids, _ = ar.ArucoDetector(DICT, params).detectMarkers(frame)
    else:
        params = ar.DetectorParameters_create()
        params.cornerRefinementMethod = ar.CORNER_REFINE_SUBPIX
        corners, ids, _ = ar.detectMarkers(frame, DICT, parameters=params)
    found = {}
    if ids is not None:
        ar.drawDetectedMarkers(frame, corners, ids)
        for i, c in zip(ids.flat, corners):
            if str(i) in found:
                return {}
            a, b, d, e = np.c_[cv2.undistortPoints(c, K, D).reshape(4, 2), np.ones(4)]
            p = np.cross(np.cross(a, d), np.cross(b, e))
            found[str(i)] = cv2.projectPoints(p, np.zeros(3), np.zeros(3), K, D)[
                0
            ].reshape(2)
    return found


def solve(xyz, uv, K, D):
    _, rs, ts, _ = cv2.solvePnPGeneric(xyz, uv, K, D, flags=cv2.SOLVEPNP_IPPE)
    candidates = []
    for r, t in zip(rs, ts):
        R = cv2.Rodrigues(r)[0]
        if (R @ xyz.T + t)[2].min() <= 0 or (-R.T @ t)[2, 0] <= 0 or R[2, 2] >= 0:
            continue
        err = np.linalg.norm(
            cv2.projectPoints(xyz, r, t, K, D)[0].reshape(-1, 2) - uv, axis=1
        )
        if np.isfinite(err).all():
            candidates.append((np.sqrt(np.mean(err**2)), r, t))
    candidates.sort(key=lambda x: x[0])
    if not candidates or (
        len(candidates) > 1 and candidates[1][0] - candidates[0][0] < 0.3
    ):
        raise ValueError("ambiguous IPPE")
    _, r, t = candidates[0]
    r, t = cv2.solvePnPRefineLM(xyz, uv, K, D, r, t)
    T = np.eye(4)
    T[:3, :3] = cv2.Rodrigues(r)[0].T
    T[:3, 3] = -T[:3, :3] @ t.ravel()
    if not np.isfinite(T).all() or T[2, 3] <= 0 or T[2, 2] >= 0:
        raise ValueError("invalid pose")
    return T


def depth_pose(uv, xyz, depth, K, D, cfg):
    """Rigid fit to three non-collinear marker centres from aligned optical Z."""
    distances = []
    for u, v in np.rint(uv).astype(int):
        patch = depth[max(0, v - 4) : v + 5, max(0, u - 4) : u + 5]
        values = patch[np.isfinite(patch) & (patch > 0)]
        if (
            len(values) < 30
            or np.percentile(values, 90) - np.percentile(values, 10)
            > cfg["depth_spread"]
        ):
            raise ValueError("marker depth unreliable")
        distances.append(np.median(values))
    rays = cv2.undistortPoints(uv.astype(float), K, D).reshape(-1, 2)
    points = np.c_[rays, np.ones(3)] * np.array(distances)[:, None]
    x, y = points - points.mean(0), xyz - xyz.mean(0)
    U, S, Vt = np.linalg.svd(x.T @ y)
    if S[1] < 1e-4:
        raise ValueError("degenerate marker triangle")
    R = Vt.T @ np.diag([1, 1, np.linalg.det(Vt.T @ U.T)]) @ U.T
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = xyz.mean(0) - R @ points.mean(0)
    if (
        T[2, 3] <= 0
        or R[2, 2] >= 0
        or np.linalg.norm(x @ R.T - y, axis=1).max() > cfg["depth_fit"]
    ):
        raise ValueError("inconsistent marker depth")
    return T


class Calibration:
    def __init__(self, cfg=CFG):
        self.cfg = cfg
        self.xyz = np.array([[*v, 0.0] for v in cfg["robot_xy"].values()])
        if cfg["checks"].keys() & cfg["robot_xy"].keys():
            raise ValueError("check ID reused")
        self.reset()

    def reset(self):
        self.T = None
        self.anchor = {}
        self.history = {
            i: deque(maxlen=self.cfg["frames"]) for i in self.cfg["robot_xy"]
        }
        self.method = None
        self.last = None
        self.status = {"valid": False, "state": "waiting"}

    def update(self, found, K, D, depth=None, stamp=None):
        cfg = self.cfg
        if stamp is None:
            stamp = 0.0
        if self.last is not None and (
            stamp < self.last or stamp - self.last > cfg["max_age"]
        ):
            self.reset()
        ids = [i for i in cfg["robot_xy"] if i in found]
        if len(ids) < 2:
            self.reset()
            return
        for i in ids:
            if (
                i in self.anchor
                and np.linalg.norm(found[i] - self.anchor[i]) > cfg["motion_px"]
            ):
                self.reset()
                break
        self.last = stamp
        for i, q in self.history.items():
            while q and stamp - q[0][0] > cfg["collect_s"]:
                q.popleft()
            if self.T is None and not q:
                self.anchor.pop(i, None)
        for i in ids:
            self.anchor.setdefault(i, found[i].copy())
            self.history[i].append((stamp, found[i].copy()))
        stable = {
            i: np.median([x[1] for x in q], axis=0)
            for i, q in self.history.items()
            if len(q) == q.maxlen
        }
        if self.T is None:
            try:
                if len(stable) == len(self.history):
                    self.T = solve(self.xyz, np.array(list(stable.values())), K, D)
                    self.method = "IPPE"
                elif (
                    depth is not None
                    and len(ids) == 3
                    and all(i in stable for i in ids)
                ):
                    self.T = depth_pose(
                        np.array([stable[i] for i in ids]),
                        np.array([[*cfg["robot_xy"][i], 0.0] for i in ids]),
                        depth,
                        K,
                        D,
                        cfg,
                    )
                    self.method = "depth3"
                else:
                    self.status.update(stable_ids=list(stable))
                    return
                self.anchor.update(stable)
            except (ValueError, cv2.error, np.linalg.LinAlgError) as exc:
                # A missing depth patch must not erase good RGB observations
                # collected for a subsequent four-point IPPE solution.
                if len(stable) == len(self.history):
                    self.reset()
                self.status.update(state=str(exc), valid=False, stable_ids=list(stable))
                return
        elif self.method == "depth3" and len(stable) == len(self.history):
            self.T = None
            return self.update(found, K, D, depth, stamp)
        predicted = dict(zip(cfg["robot_xy"], project(self.T, K, D, self.xyz)))
        # Include the last stable positions used for fitting even if temporarily hidden.
        residual = {
            i: float(np.linalg.norm(predicted[i] - found.get(i, self.anchor[i])))
            for i in self.anchor
        }
        err = max(residual.values())
        detail = dict(
            per_id_px=residual,
            rms_px=float(np.sqrt(np.mean(np.square(list(residual.values()))))),
            method=self.method,
        )
        if not err <= cfg["preview_px"]:
            self.reset()
            self.status.update(state="reprojection", px=err, **detail)
            return
        checks = cfg["checks"]
        delta = None
        if checks and found.keys() >= checks.keys():
            delta = float(
                max(
                    np.linalg.norm(pixel_to_table(self.T, K, D, found[i], z=p[2]) - p)
                    for i, p in checks.items()
                )
            )
        valid = (
            len(ids) >= 3
            and err <= cfg["max_px"]
            and delta is not None
            and delta <= cfg["max_check"]
        )
        self.status = dict(
            valid=valid,
            state="verified" if valid else "preview",
            px=err,
            check_m=delta,
            **detail
        )
        return self.T


def cloud(depth, T, K, D, cfg=CFG):
    s = cfg["step"]
    v, u = np.nonzero(np.isfinite(depth[::s, ::s]) & (depth[::s, ::s] > 0))
    u, v = u * s, v * s
    if len(v) < 100:
        raise ValueError("depth missing")
    xy = cv2.undistortPoints(np.stack([u, v], 1).astype(float), K, D).reshape(-1, 2)
    p = (np.c_[xy, np.ones(len(v))] * depth[v, u, None]) @ T[:3, :3].T + T[:3, 3]
    lo, hi = cfg["roi"]
    p = p[((p >= lo) & (p <= hi)).all(1)]
    for a, b in cfg["exclude"]:
        p = p[~((p >= a) & (p <= b)).all(1)]
    return p


def clusters(p, cfg=CFG):
    # RANSAC constrained to the known tabletop neighbourhood.
    tol = cfg["plane_tol"]
    q = p[abs(p[:, 2]) < 0.04]
    if len(q) < 100:
        raise ValueError("table missing")
    rng = np.random.default_rng(11)
    a, b, c = q[rng.integers(len(q), size=(3, 80))]
    normals = np.cross(b - a, c - a)
    normals /= np.maximum(1e-12, np.linalg.norm(normals, axis=1, keepdims=True))
    normals *= np.sign(normals[:, 2:])
    offsets = (a * normals).sum(1)
    sample = q[rng.integers(len(q), size=1500)]
    scores = (
        (abs(sample @ normals.T - offsets) < tol).sum(0)
        * (normals[:, 2] > 0.97)
        * (abs(offsets) < 0.025)
    )
    i = scores.argmax()
    if scores[i] < 450:
        raise ValueError("weak table")
    q = q[abs(q @ normals[i] - offsets[i]) < tol]
    if len(q) < 100:
        raise ValueError("weak plane")
    center = q.mean(0)
    n = np.linalg.eigh(np.cov(q.T))[1][:, 0]
    n *= np.sign(n[2])
    d = center @ n
    if n[2] < 0.97 or abs(d) > 0.025:
        raise ValueError("plane tilt")
    p = p[p @ n - d > tol * 1.5]
    groups = []
    if len(p) > 24:
        dist = cKDTree(p).query(p, 9)[0][:, 1:].mean(1)
        p = p[dist <= dist.mean() + 2 * dist.std()]
        tree = cKDTree(p)
        seen = np.zeros(len(p), bool)
        for i in range(len(p)):
            if seen[i]:
                continue
            idx = [i]
            seen[i] = True
            for j in idx:
                for k in tree.query_ball_point(p[j], cfg["cluster"]):
                    if not seen[k]:
                        seen[k] = True
                        idx.append(k)
            if len(idx) >= 25:
                groups.append(p[idx])
    return (n, d), groups


def rectangle(p, plane):
    n, d = plane
    heights = p @ n - d
    h = np.quantile(heights, 0.97)
    top = p[abs(heights - h) < 0.005]
    if len(top) < 12:
        return
    # Orthonormal table basis. A base-XY fit foreshortens a tilted face.
    ex = np.array([1.0, 0.0, 0.0]) - n[0] * n
    ex /= np.linalg.norm(ex)
    basis = np.stack((ex, np.cross(n, ex)), axis=1)
    (u, v), (a, b), angle = cv2.minAreaRect((top @ basis).astype("f"))
    if min(a, b) < 0.008:
        return
    theta = np.deg2rad(angle) + (a < b) * np.pi / 2
    axis = basis @ [np.cos(theta), np.sin(theta)]
    yaw = (np.arctan2(axis[1], axis[0]) + np.pi / 2) % np.pi - np.pi / 2
    x, y, z = basis @ [u, v] + n * (d + h)
    return dict(
        x=x,
        y=y,
        z=z,
        yaw=yaw,
        length=max(a, b),
        width=min(a, b),
        height=h,
        support=len(top),
        yaw_valid=max(a, b) > 1.12 * min(a, b),
    )


def match(groups, detections, shape, T, K, D):
    if not groups or not detections:
        return {}
    H, W = shape[:2]
    p = np.vstack(groups)
    uv = np.rint(project(T, K, D, p)).astype(int)
    z = (p - T[:3, 3]) @ T[:3, 2]
    u, v = uv.T
    valid = (u >= 0) & (v >= 0) & (u < W) & (v < H) & (z > 0)
    u, v = u.clip(0, W - 1), v.clip(0, H - 1)
    buf = np.full((H, W), np.inf)
    np.minimum.at(buf, (v, u), z[valid])
    visible = valid & (z <= cv2.erode(buf, np.ones((3, 3), "uint8"))[v, u] + 0.01)
    labels = np.repeat(np.arange(len(groups)), list(map(len, groups)))
    scores = []
    for name, conf, poly in detections:
        mask = cv2.fillPoly(np.zeros((H, W), "uint8"), [np.int32(poly)], 1)
        inside = visible & mask[v, u].astype(bool)
        scores.append(
            np.bincount(labels[inside], minlength=len(groups))
            / np.maximum(15, np.bincount(labels[visible], minlength=len(groups)))
        )
    scores = np.array(scores)
    out = {}
    for j, g in enumerate(groups):
        i = scores[:, j].argmax()
        if visible[labels == j].sum() < max(12, 0.25 * len(g)):
            continue
        if (
            scores[i, j] < 0.6
            or (scores[i] > 0.4).sum() != 1
            or (scores[:, j] > 0.4).sum() != 1
        ):
            continue
        out[j] = (*detections[i][:2], scores[i, j])
    return out


def box_quaternion(o):
    n = np.asarray(o["normal"])
    x, y = np.cos(o["yaw"]), np.sin(o["yaw"])
    axis = np.array([x, y, -(x * n[0] + y * n[1]) / n[2]])
    axis /= np.linalg.norm(axis)
    return Rotation.from_matrix(np.column_stack((axis, np.cross(n, axis), n))).as_quat()


def describe(o):
    top = np.array([o[k] for k in ("x", "y", "z")])
    bottom = top - np.array(o["normal"]) * o["height"]
    o.update(
        top=top.tolist(), bottom=bottom.tolist(), center=((top + bottom) / 2).tolist()
    )
    return o


def smooth(objects, previous):
    used = set()
    for o in objects:
        near = [
            i
            for i, a in enumerate(previous)
            if a["name"] == o["name"]
            and np.linalg.norm(np.array(a["top"]) - o["top"]) < 0.006
            and abs(np.sin(a["yaw"] - o["yaw"])) < 0.12
        ]
        if len(near) == 1 and near[0] not in used:
            used.add(near[0])
            old = previous[near[0]]
            for k in ("x", "y", "z", "height", "length", "width"):
                o[k] = 0.5 * (o[k] + old[k])
            o["yaw"] = np.angle(np.exp(2j * old["yaw"]) + np.exp(2j * o["yaw"])) / 2
            describe(o)
    return objects
