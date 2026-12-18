"""Fits a box of known size standing on the table to its silhouettes in both cameras."""
import cv2
import numpy as np
from scipy.optimize import minimize

SIZE = (0.075, 0.075, 0.110)  # m


def corners(x, y, yaw, size=SIZE):
    c, s = np.cos(yaw), np.sin(yaw)
    flat = [(a * size[0] / 2, b * size[1] / 2) for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    return np.array([(x + c * a - s * b, y + s * a + c * b, z) for z in (0, size[2]) for a, b in flat])


def silhouette(camera, pose, size=SIZE):
    return cv2.convexHull(np.float32(camera.project(corners(*pose, size))))[:, 0]


def overlap(first, second):
    common = cv2.intersectConvexConvex(np.float32(first), np.float32(second))[0]
    return common / (cv2.contourArea(np.float32(first)) + cv2.contourArea(np.float32(second)) - common)


def fit(seen, size=SIZE):
    """seen: [(camera, convex outline in pixels)]. Returns (x, y, yaw) and the overlap in each picture."""
    middle = np.mean([c.on_plane(o, size[2] / 2).mean(0) for c, o in seen], axis=0)
    score = lambda p: -np.mean([overlap(silhouette(c, p, size), o) for c, o in seen])
    best = None
    for yaw in np.radians((0, 22, 45, 67)):
        simplex = np.array([[*middle, yaw], [middle[0] + 0.02, middle[1], yaw], [middle[0], middle[1] + 0.02, yaw],
                            [*middle, yaw + 0.3]])
        found = minimize(score, simplex[0], method="Nelder-Mead", options={"initial_simplex": simplex, "xatol": 1e-4, "fatol": 1e-5})
        if best is None or found.fun < best.fun:
            best = found
    quarter = np.pi / 2
    pose = (best.x[0], best.x[1], (best.x[2] + quarter / 2) % quarter - quarter / 2)
    return pose, [overlap(silhouette(c, pose, size), o) for c, o in seen]
