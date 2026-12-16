"""Limit the frame rate of mujoco.viewer.launch_passive, which otherwise redraws at the display rate (100-120 Hz)."""
import time

FPS = 30
DRAW_GAP = 0.004  # s, the viewer lock is free this long per frame: enough to start one redraw


def pace(viewer, start, fps=FPS):
    """Call at the end of a loop pass that began at `start`. The viewer cannot redraw while the lock is held."""
    with viewer.lock():
        time.sleep(max(0.0, 1 / fps - DRAW_GAP - (time.time() - start)))
    time.sleep(DRAW_GAP)
