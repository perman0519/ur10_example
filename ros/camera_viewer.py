import io
import json
import os
import struct
import threading
import time
from collections import deque
from contextlib import closing
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
import websocket
from PIL import Image
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage


TOPICS = {
    'color': '/camera/camera/color/image_raw/compressed',
    'webcam': '/webcam/image_raw/compressed',
    'depth': '/camera/camera/aligned_depth_to_color/image_raw/compressedDepth',
}
IDLE_SECONDS = 5
frames = {}
viewed = 0
lock = threading.Lock()


def decode(name, payload):
    message = deserialize_message(payload, CompressedImage)
    data = message.data.tobytes()
    stamp = message.header.stamp
    info = dict(frame_id=message.header.frame_id, stamp=f'{stamp.sec}.{stamp.nanosec:09d}',
                size_bytes=len(data), encoding=message.format)
    if name == 'depth':
        if not message.format.startswith('16UC1; compressedDepth png'):
            raise ValueError(message.format)
        depth = np.asarray(Image.open(io.BytesIO(data[12:])), dtype=np.uint16)
        info['center_raw'] = int(depth[depth.shape[0] // 2, depth.shape[1] // 2])
        image = Image.fromarray(np.minimum(depth // 8, 255).astype(np.uint8))
    else:
        image = Image.open(io.BytesIO(data))
    info.update(width=image.width, height=image.height)
    if image.format != 'JPEG':
        output = io.BytesIO()
        image.convert('RGB').save(output, 'JPEG', quality=85)
        data = output.getvalue()
    return info, data


def receive(ws):
    subscriptions = {}
    times = {name: deque(maxlen=30) for name in TOPICS}
    next_id = 1
    while time.monotonic() - viewed < IDLE_SECONDS:
        packet = ws.recv()
        if not packet:
            return
        if isinstance(packet, str):
            event = json.loads(packet)
            if event['op'] == 'unadvertise':
                subscriptions = {key: pair for key, pair in subscriptions.items()
                                 if pair[1] not in event['channelIds']}
            if event['op'] != 'advertise':
                continue
            requests = []
            for channel in event['channels']:
                for name, topic in TOPICS.items():
                    if (channel['topic'] == topic and channel['encoding'] == 'cdr'
                            and channel['schemaName'] == 'sensor_msgs/msg/CompressedImage'):
                        subscriptions[next_id] = name, channel['id']
                        requests.append(dict(id=next_id, channelId=channel['id']))
                        next_id += 1
            if requests:
                ws.send(json.dumps(dict(op='subscribe', subscriptions=requests)))
            continue
        if packet[0] != 1 or len(packet) < 13:
            continue
        sub_id = struct.unpack_from('<I', packet, 1)[0]
        subscription = subscriptions.get(sub_id)
        if not subscription:
            continue
        name, _ = subscription
        try:
            info, jpeg = decode(name, packet[13:])
        except (ValueError, RuntimeError, OSError) as error:
            print(name, error)
            continue
        now = time.monotonic()
        history = times[name]
        history.append(now)
        info['fps'] = round((len(history) - 1) / (now - history[0]), 1) if len(history) > 1 else 0
        with lock:
            frames[name] = now, info, jpeg


def connect():
    while True:
        if time.monotonic() - viewed >= IDLE_SECONDS:
            time.sleep(0.1)
            continue
        try:
            with closing(websocket.create_connection(os.environ['FOXGLOVE_URL'], timeout=10,
                                                     subprotocols=['foxglove.sdk.v1'])) as ws:
                receive(ws)
        except (OSError, websocket.WebSocketException) as error:
            print('Foxglove:', error)
            time.sleep(2)


class Viewer(BaseHTTPRequestHandler):
    def do_GET(self):
        global viewed
        viewed = time.monotonic()
        path = self.path.split('?')[0]
        with lock:
            current = frames.copy()
        now = time.monotonic()
        if path == '/':
            mime, body = 'text/html; charset=utf-8', Path(__file__).with_suffix('.html').read_bytes()
        elif path == '/status':
            status = {name: dict(topic=topic) for name, topic in TOPICS.items()}
            for name, (received, info, _) in current.items():
                status[name].update(info, age_ms=int((now-received)*1000))
                if now-received > 2:
                    status[name]['fps'] = 0
            mime, body = 'application/json', json.dumps(status).encode()
        elif path in {f'/{name}.jpg' for name in TOPICS}:
            frame = current.get(path[1:-4])
            if not frame or now-frame[0] > 2:
                self.send_error(503)
                return
            mime, body = 'image/jpeg', frame[2]
        else:
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header('Content-Type', mime)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def log_request(self, *args):
        pass


if __name__ == '__main__':
    threading.Thread(target=connect, daemon=True).start()
    ThreadingHTTPServer(('0.0.0.0', 8766), Viewer).serve_forever()
