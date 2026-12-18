"""Local MediaPipe Tasks sender. Only the pose leaves the capture loop."""
import json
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

    def send(self, timestamp, pose=None, confidence=0.0):
        self.seq += 1
        if pose is None:
            self.track = self.seq  # Detect reacquisition even if the LOST datagram is dropped.
        packet = dict(version=1, seq=self.seq, timestamp=timestamp, track=self.track,
                      tracking=pose is not None, confidence=confidence, hand=pose)
        self.socket.sendto(json.dumps(packet, allow_nan=False).encode(), self.address)


def landmarker(mp, threshold):
    vision = mp.tasks.vision
    options = vision.HandLandmarkerOptions(
        base_options=mp.tasks.BaseOptions(model_asset_path=str(ROOT / ".cache/hand_landmarker.task")),
        running_mode=vision.RunningMode.VIDEO, num_hands=2,
        min_hand_detection_confidence=threshold, min_hand_presence_confidence=threshold,
        min_tracking_confidence=threshold)
    return vision.HandLandmarker.create_from_options(options)


def camera(config, sender):
    import cv2
    import mediapipe as mp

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
        finally:
            capture.release()


if __name__ == "__main__":
    settings = json.loads(CONFIG.read_text())
    camera(settings, Sender(settings["port"]))
