"""One steady number per object: survives the robot hiding it, people moving it and taking it away for a while.

The Jetson counts up whenever it loses sight of something for a second, so its ids are only used to follow an object
from one message to the next.
"""
import numpy as np

SAME_PLACE = 0.03    # m, something this close to a missing object is that object
SAME_SIZE = 0.25     # relative difference allowed between objects without a class
GONE_AFTER = 1.5     # s in plain view without a detection -> the object was taken away
FORGET_HIDDEN = 60.0 # s, a hidden object is not believed in any longer
SURE = 0.6           # confidence of an outline that has to do without depth


class ObjectMemory:
    def __init__(self):
        self.objects = {}  # number -> detection + "id" (number), "first", "seen" (times), "hidden" (bool)
        self.numbers = {}  # id of the Jetson -> number
        self.missing = {}  # number -> time since when it should be visible but is not
        self.gone = {}     # number -> class of an object that was taken away: it gets its number back

    def update(self, found, hidden, now, labelled=True, webcam_sees=lambda o: False, depth_live=True):
        """found: objects of one message, hidden(o): the robot blocks the D435i's view of o, labelled: the classifier
        runs, webcam_sees(o): nothing is between o and the
        camera that outlined it, depth_live: the D435i works.
        Returns {number: older number} for objects that turned out to be one known before."""
        here = {}
        waiting = []
        for o in trusted(found, hidden, webcam_sees, depth_live):
            number = self.numbers.get(o["id"])
            if number in self.objects and number not in here:
                here[number] = o
            else:
                waiting.append(o)
        for o in waiting:
            near = [n for n, k in self.objects.items() if n not in here and distance(o, k) < SAME_PLACE]
            here[min(near, key=lambda n: distance(o, self.objects[n])) if near else self.free(here)] = o
        for number, o in here.items():
            old = self.objects.get(number)
            self.numbers = {i: n for i, n in self.numbers.items() if n != number}
            self.numbers[o["id"]] = number
            o = {**o, "id": number, "first": old["first"] if old else now, "seen": now, "hidden": False,
                 "settled": bool(old and old.get("settled"))}
            if old and not o["judged"]:
                o["name"], o["conf"] = old["name"], old["conf"]
            self.objects[number] = o
            self.missing.pop(number, None)
        for number, k in list(self.objects.items()):
            if number in here:
                continue
            if any(distance(self.objects[n], k) < SAME_PLACE for n in here):  # seen right there under another number
                self.drop(number, remember=False)
            elif hidden(k):
                k["hidden"] = True
                self.missing.pop(number, None)
                if now - k["seen"] > FORGET_HIDDEN:
                    self.drop(number)
            elif now - self.missing.setdefault(number, now) > GONE_AFTER:
                self.drop(number)
        return self.recognise(here, labelled)

    def recognise(self, here, labelled):
        """What the camera sees beats what is remembered: something that turned up after an object was hidden (also
        while the robot still covers the old place) or taken away, and is of the same class, is that object."""
        merged = {}
        for old in sorted((n for n, k in self.objects.items() if n not in here and k["hidden"]),
                          key=lambda n: -self.objects[n]["seen"]):
            k = self.objects[old]
            new = [n for n in here if n not in merged and self.objects[n]["first"] > k["seen"]
                   and same_object(self.objects[n], k, labelled)]
            if len(new) == 1:
                merged[new[0]] = old
        for n in here:
            name = self.objects[n]["name"]
            if n not in merged and n not in self.gone and name is not None and not self.objects[n].get("settled"):
                back = [g for g, c in self.gone.items() if c == name and g not in merged.values()]
                if back:
                    merged[n] = back[-1]
                else:
                    self.objects[n]["settled"] = True
        for n, old in merged.items():
            self.objects[old] = {**self.objects.pop(n), "id": old, "settled": True}
            self.numbers = {i: old if m == n else m for i, m in self.numbers.items()}
            self.missing.pop(old, None)
            self.gone.pop(old, None)
        for n in here:
            if n in self.objects and self.objects[n].get("settled"):
                self.gone.pop(n, None)
        return merged

    def free(self, here):
        number = 1
        while number in self.objects or number in self.gone or number in here:
            number += 1
        return number

    def drop(self, number, remember=True):
        k = self.objects.pop(number)
        self.missing.pop(number, None)
        if remember and k["name"] is not None:
            self.gone.pop(number, None)
            self.gone[number] = k["name"]


POSE = ("x", "y", "z", "yaw", "length", "width")


def trusted(found, hidden, webcam_sees, depth_live=True):
    """One camera that sees an object well is enough. The depth pose counts where the D435i has a free view of it.
    Where the robot is in its way the depth shows only a piece of the object (or the robot), and next to a marker or
    the robot it may show nothing: then the outline of a camera with a free view counts."""
    out = []
    for o in found:
        w, depth = o.get("webcam"), o.get("depth", True)
        views = o.get("outlines", [w] if w else [])
        clear = next((v for v in views if webcam_sees(v)), None)
        if depth and not hidden(o) and (clear is None or not hidden(clear)):
            if clear and clear.get("conf", 0) >= SURE and o.get("name") is None:
                o = {**o, "name": clear["name"], "conf": clear["conf"], "judged": True}
            out.append({**o, "source": "depth"})
        elif clear is not None:
            confidence = clear.get("conf", o["conf"])
            if depth or not depth_live or hidden(clear) or confidence >= SURE:
                out.append({**o, **{k: clear[k] for k in POSE}, "source": clear.get("camera", "C920"),
                            "webcam": clear, "name": clear.get("name", o["name"]), "conf": confidence})
    return out


def distance(a, b):
    return np.hypot(a["x"] - b["x"], a["y"] - b["y"])


def same_size(a, b):
    return all(abs(a[k] - b[k]) <= SAME_SIZE * max(a[k], b[k]) for k in ("length", "width", "z"))


def same_object(new, old, labelled):
    """The class decides. The size only counts where a class is missing: a half hidden object measures too small."""
    if new["name"] is not None and old["name"] is not None:
        return new["name"] == old["name"]
    return same_size(new, old) and (old["name"] is None or not labelled)
