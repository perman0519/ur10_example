"""Repeatable, camera-free loopback input for the interactive viewer."""
import json
import math
import time

from hand_tracker import CONFIG, Sender


def sample(t):
    phase = t * math.pi / 3
    return dict(x=0.5 + 0.095 * math.sin(phase),
                y=0.5 - 0.14 * math.sin(phase * 2),
                palm_scale=0.15 * (1 + 0.18 * math.sin(phase / 2)),
                roll=0.65 * math.sin(phase), pinch_ratio=0.58 + 0.53 * math.cos(phase))


if __name__ == "__main__":
    config = json.loads(CONFIG.read_text())
    sender = Sender(config["port"])
    start = deadline = time.monotonic()
    while True:
        now = time.monotonic()
        sender.send(now, sample(now - start), 0.99)
        deadline += 1 / config["fps"]
        if deadline <= now:
            deadline = now + 1 / config["fps"]
        time.sleep(max(0, deadline - time.monotonic()))
