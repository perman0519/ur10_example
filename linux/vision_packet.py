"""Validate measured poses before handing them to the existing vision preview."""
import math

MAX_AGE = 0.6


def fresh_measurement(obj, now):
    if "calibration_valid" not in obj and "source" not in obj:
        return True  # original vision_yolo.py
    try:
        return (obj.get("calibration_valid") is True and obj.get("yaw_valid") is True
                and 0 <= now - obj["timestamp"] <= MAX_AGE
                and 0.6 <= obj["pose_confidence"] <= 1
                and all(math.isfinite(obj[k]) for k in
                        ("x", "y", "z", "yaw", "length", "width", "height", "conf"))
                and min(obj["length"], obj["width"], obj["height"], obj["z"]) > 0)
    except (KeyError, TypeError, ValueError):
        return False


def candidates(packet, now):
    objects = packet.get("objects", [])
    if "calibration_valid" not in packet and "source" not in packet:
        return [o for o in objects if fresh_measurement(o, now)]
    if packet.get("calibration_valid") is not True or packet.get("state") != "ok":
        return []
    return [o for o in objects if o.get("calibration_valid") is True
            and o.get("source") == packet.get("source") and fresh_measurement(o, now)]
