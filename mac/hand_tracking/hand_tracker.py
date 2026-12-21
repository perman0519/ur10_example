"""Local MediaPipe Tasks sender. Only the pose leaves the capture loop."""
import json
import os
from pathlib import Path
import socket
import time

from filters import PoseFilter
from gesture import Selector

ROOT = Path(__file__).resolve().parent
CONFIG = ROOT / "config.json"
CAMERA_ERROR = ("카메라를 열거나 읽을 수 없습니다. 시스템 설정 → 개인정보 보호 및 보안 → "
                "카메라에서 실행한 터미널 또는 IDE를 허용하고 앱을 완전히 종료 후 다시 여세요. "
                "다른 카메라 앱을 닫고 config.json의 camera 번호도 확인하세요.")


class Sender:
    def __init__(self, port):
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.address = ("127.0.0.1", port)
        self.seq = time.monotonic_ns()
        self.track = self.seq
        self.camera_session = 0

    def send(self, timestamp, pose=None, confidence=0.0):
        self.seq += 1
        if pose is None:
            self.track = self.seq  # Detect reacquisition even if the LOST datagram is dropped.
        packet = dict(version=1, seq=self.seq, timestamp=timestamp, track=self.track,
                      tracking=pose is not None, confidence=confidence, hand=pose)
        if self.camera_session:
            packet["camera_session"] = self.camera_session
        self.socket.sendto(json.dumps(packet, allow_nan=False).encode(), self.address)


def landmarker(mp, threshold):
    vision = mp.tasks.vision
    options = vision.HandLandmarkerOptions(
        base_options=mp.tasks.BaseOptions(model_asset_path=str(ROOT / ".cache/hand_landmarker.task")),
        running_mode=vision.RunningMode.VIDEO, num_hands=2,
        min_hand_detection_confidence=threshold, min_hand_presence_confidence=threshold,
        min_tracking_confidence=threshold)
    return vision.HandLandmarker.create_from_options(options)


WINDOW = "UR10 | Hand Tracking"
CHAINS = ((0, 1, 2, 3, 4), (0, 5, 6, 7, 8), (5, 9, 10, 11, 12),
          (9, 13, 14, 15, 16), (13, 17, 18, 19, 20), (17, 0))


def draw(cv2, frame, hand, pose, fps):
    height, width = frame.shape[:2]
    green, amber = (130, 230, 90), (40, 190, 255)
    label = "LOST  |  Show one palm"
    if hand:
        points = [(round(p.x * width), round(p.y * height)) for p in hand.points]
        for chain in CHAINS:
            for a, b in zip(chain, chain[1:]):
                cv2.line(frame, points[a], points[b], green, 2, cv2.LINE_AA)
        cv2.line(frame, points[4], points[8], amber, 3, cv2.LINE_AA)
        for point in points:
            cv2.circle(frame, point, 4, (255, 255, 255), -1, cv2.LINE_AA)
        center = (round(pose["x"] * width), round(pose["y"] * height))
        cv2.drawMarker(frame, center, amber, cv2.MARKER_CROSS, 26, 4)
        label = (f"TRACKING  |  {hand.side} confidence {hand.confidence:.2f}"
                 f"  |  Pinch {pose['pinch_ratio']:.2f}")
    cv2.rectangle(frame, (0, 0), (width, 44), (32, 29, 26), -1)
    cv2.putText(frame, f"{label}  |  {fps:.1f} FPS", (14, 30),
                cv2.FONT_HERSHEY_SIMPLEX, min(0.72, width / 1400), green if hand else amber, 2, cv2.LINE_AA)
    cv2.imshow(WINDOW, frame)


def camera(config, sender):
    import cv2
    import mediapipe as mp

    sender.camera_session = int(os.environ.get("HAND_CAMERA_SESSION", "0"))
    selector = Selector()
    smooth = PoseFilter(config["ema_seconds"])
    threshold = config["min_confidence"]
    with landmarker(mp, threshold) as detector:
        capture = cv2.VideoCapture(config["camera"], cv2.CAP_AVFOUNDATION)
        try:
            if not capture.isOpened():
                raise SystemExit(CAMERA_ERROR)
            capture.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
            capture.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
            capture.set(cv2.CAP_PROP_FPS, config["fps"])
            fps = 0
            previous = None
            while True:
                ok, frame = capture.read()
                now = time.monotonic()
                if not ok:
                    raise SystemExit(CAMERA_ERROR)
                frame = cv2.flip(frame, 1)
                image = mp.Image(image_format=mp.ImageFormat.SRGB,
                                 data=cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
                result = detector.detect_for_video(image, int(now * 1000))
                hand = selector.select(result, frame.shape[1] / frame.shape[0], threshold)
                if now - smooth.last >= config["timeout_ms"] / 1000:
                    smooth.update(now, None)
                pose = smooth.update(now, hand.pose if hand else None)
                sender.send(now, pose, hand.confidence if hand else 0.0)
                if previous is not None:
                    current = 1 / max(now - previous, 1e-6)
                    fps = current if not fps else fps + 0.1 * (current - fps)
                previous = now
                draw(cv2, frame, hand, pose, fps)
                if cv2.waitKey(1) in (27, ord("q")) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                    break
        finally:
            capture.release()
            cv2.destroyAllWindows()


if __name__ == "__main__":
    settings = json.loads(CONFIG.read_text())
    camera(settings, Sender(settings["port"]))
