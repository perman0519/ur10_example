"""Geometry in the mirrored image. Distances use image width as the unit."""
from dataclasses import dataclass
import math


@dataclass
class Hand:
    side: str
    confidence: float
    points: list
    pose: dict


def measure(landmarks, category, aspect):
    if len(landmarks) != 21 or not 0 <= category.score <= 1:
        return None
    if any(not (-0.1 <= p.x <= 1.1 and -0.1 <= p.y <= 1.1 and -2 <= p.z <= 2)
           for p in landmarks):
        return None
    points = [(p.x, p.y / aspect) for p in landmarks]
    wrist, middle = points[0], points[9]
    length = math.dist(wrist, middle)
    width = math.dist(points[5], points[17])
    # Prefer the less foreshortened span when the palm tilts.
    size = max(length, 1.12 * width)
    if not 0.025 <= size <= 0.65 or min(length, width) < 0.30 * size:
        return None
    dx, dy = middle[0] - wrist[0], middle[1] - wrist[1]
    across = (points[17][0] - points[5][0], points[17][1] - points[5][1])
    if abs(dx * across[1] - dy * across[0]) < 0.25 * width * length:
        return None
    x, y = (sum(getattr(landmarks[i], axis) for i in (0, 5, 9, 13, 17)) / 5
            for axis in ("x", "y"))
    pinch = math.dist(points[4], points[8]) / size
    if not (0 <= x <= 1 and 0 <= y <= 1 and pinch <= 3):
        return None
    return Hand(category.category_name, category.score, landmarks,
                dict(x=x, y=y, palm_scale=size, roll=math.atan2(dx, -dy), pinch_ratio=pinch))


class Selector:
    """Lock by handedness and proximity. A failed match always emits LOST first."""
    def __init__(self):
        self.last = None

    def select(self, result, aspect, threshold):
        candidates = []
        for points, labels in zip(result.hand_landmarks, result.handedness):
            if labels and labels[0].score >= threshold:
                hand = measure(points, labels[0], aspect)
                if hand:
                    candidates.append(hand)
        if not self.last:
            self.last = max(candidates, key=lambda h: h.confidence, default=None)
        else:
            prev = self.last.pose

            def matches(hand):
                p = hand.pose
                return (hand.side == self.last.side
                        and math.hypot(p["x"] - prev["x"], (p["y"] - prev["y"]) / aspect) < 0.12
                        and 0.65 < p["palm_scale"] / prev["palm_scale"] < 1.55
                        and abs(math.remainder(p["roll"] - prev["roll"], math.tau)) < 0.9)

            matched = list(filter(matches, candidates))
            self.last = matched[0] if len(matched) == 1 else None
        return self.last
