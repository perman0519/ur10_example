"""Time-based smoothing for uneven camera frame intervals."""
import math


class PoseFilter:
    def __init__(self, seconds):
        for key in ("x", "y", "palm_scale", "roll", "pinch_ratio"):
            if not 0 <= seconds[key] <= 1:
                raise ValueError(f"ema_seconds.{key} must be between 0 and 1")
        self.seconds = seconds
        self.pose = None
        self.last = 0

    def update(self, now, pose):
        if pose is None or self.pose is None:
            self.pose = None if pose is None else pose.copy()
        else:
            for key, target in pose.items():
                tau = self.seconds[key]
                alpha = -math.expm1(-(now - self.last) / tau) if tau else 1.0
                delta = target - self.pose[key]
                if key == "roll":
                    delta = math.remainder(delta, math.tau)
                self.pose[key] += alpha * delta
            self.pose["roll"] = math.remainder(self.pose["roll"], math.tau)
        self.last = now
        return self.pose
