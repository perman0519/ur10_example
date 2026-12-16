"""Keep objects that the robot hides from the camera, drop the ones that were really taken away."""
import numpy as np

SAME_PLACE = 0.03    # m, a new id this close to a missing object is the same object
SAME_SIZE = 0.25     # relative difference allowed when an object reappears somewhere else
GONE_AFTER = 1.5     # s in plain view without a detection -> the object is gone


class ObjectMemory:
    def __init__(self):
        self.objects = {}  # id -> detection + "seen" (time) + "hidden" (bool)
        self.missing = {}  # id -> time since when it should be visible but is not

    def update(self, found, hidden, now):
        """found: objects of one message, hidden(o): the robot blocks the view of o.
        Returns {old id: new id} for objects that came back under another id."""
        found = [o for o in found if not hidden(o)]
        lost = {i: o for i, o in self.objects.items() if i not in {f["id"] for f in found}}
        new = [o for o in found if o["id"] not in self.objects]
        renamed = {}
        for o in new:
            near = [i for i, k in lost.items() if i not in renamed and distance(o, k) < SAME_PLACE]
            if near:
                renamed[min(near, key=lambda i: distance(o, lost[i]))] = o["id"]
        # what the camera sees beats what is remembered: a newcomer of the same size is the hidden object, moved
        # (also while the robot still covers the old place)
        left = [o for o in new if o["id"] not in renamed.values()]
        moved = [i for i, k in lost.items() if i not in renamed and k["hidden"]]
        pairs = [(i, o["id"]) for i in moved for o in left if same_size(o, lost[i])]
        if len(pairs) == 1:
            renamed.update(pairs)
        for i in renamed:
            del self.objects[i]
            self.missing.pop(i, None)
        for o in found:
            self.objects[o["id"]] = {**o, "seen": now, "hidden": False}
            self.missing.pop(o["id"], None)
        for i, k in list(self.objects.items()):
            if k["seen"] == now:
                continue
            if hidden(k):
                k["hidden"] = True
                self.missing.pop(i, None)
            elif now - self.missing.setdefault(i, now) > GONE_AFTER:
                del self.objects[i], self.missing[i]
        return renamed


def distance(a, b):
    return np.hypot(a["x"] - b["x"], a["y"] - b["y"])


def same_size(a, b):
    return all(abs(a[k] - b[k]) <= SAME_SIZE * max(a[k], b[k]) for k in ("length", "width", "z"))
