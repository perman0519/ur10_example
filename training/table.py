"""Table markers and camera geometry for the training tools. Same formulas as ros2_ws/src/ur10_classifier/src/camera.cpp."""
from pathlib import Path

import cv2
import numpy as np

TABLE = Path(__file__).resolve().parent.parent / "ros2_ws/src/ur10_vision/config/table_markers.yaml"


class Camera:
    def __init__(self, K, D, position, quaternion):
        x, y, z, w = quaternion
        self.K, self.D, self.t = np.asarray(K, float).reshape(3, 3), np.asarray(D, float), np.asarray(position, float)
        self.R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                           [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                           [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])

    def project(self, points):
        rvec = cv2.Rodrigues(self.R.T)[0]
        return cv2.projectPoints(np.float64(points).reshape(-1, 1, 3), rvec, -self.R.T @ self.t, self.K, self.D)[0][:, 0]

    def on_plane(self, pixels, z):
        """Base x, y where the rays through the pixels meet the plane at height z."""
        rays = cv2.undistortPoints(np.float64(pixels).reshape(-1, 1, 2), self.K, self.D)[:, 0]
        rays = np.c_[rays, np.ones(len(rays))] @ self.R.T
        return (self.t + rays * ((z - self.t[2]) / rays[:, 2])[:, None])[:, :2]


def table_area(markers, camera, shape):
    """Pixel rectangle x0, y0, x1, y1 around the table area, up to 8 cm above it. markers: [(x, y)] of the corners."""
    markers = np.asarray(markers, float)
    middle = markers.mean(0)
    wide = middle + (markers - middle) * 1.12
    pixels = np.vstack([camera.project(np.c_[wide, np.full(len(wide), z)]) for z in (0, 0.08)])
    x0, y0 = np.clip(pixels.min(0), 0, [shape[1] - 1, shape[0] - 1]).astype(int)
    x1, y1 = np.clip(pixels.max(0), 1, [shape[1], shape[0]]).astype(int)
    return x0, y0, x1, y1
