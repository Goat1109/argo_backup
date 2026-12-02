"""Display the bounded bitmap and trail already accumulated by EPIC."""
import base64
import math
import struct
import threading
import time
import zlib


def png_mask(bitmap, width, height):
    stride = (width + 7) // 8
    scanlines = bytearray(height * (stride + 1))
    for row in range(height):
        offset = row * stride
        start = offset + row + 1
        scanlines[start:start + stride] = bitmap[offset:offset + stride]

    def chunk(kind, payload):
        return (struct.pack('!I', len(payload)) + kind + payload
                + struct.pack('!I', zlib.crc32(kind + payload)))

    png = (b'\x89PNG\r\n\x1a\n'
           + chunk(b'IHDR', struct.pack('!IIBBBBB', width, height, 1, 3, 0, 0, 0))
           + chunk(b'PLTE', b'\xff\xff\xff\x45\x60\x65')
           + chunk(b'tRNS', b'\x00\xff')
           + chunk(b'IDAT', zlib.compress(scanlines, 1))
           + chunk(b'IEND', b''))
    return base64.b64encode(png).decode('ascii')


class EpicMapReader:
    def __init__(self, active_job):
        self.active_job = active_job
        self.lock = threading.Lock()
        self.job = None
        self.latest = {'status': 'idle'}
        self.image_key = None
        self.last_received = -math.inf
        self.error = None
        self.subscription = None

    def attach(self, node):
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        try:
            from epic_ros2.msg import WebMap
        except ImportError:
            self.error = 'EPIC 웹 지도 메시지를 불러올 수 없습니다.'
            return
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subscription = node.create_subscription(WebMap, '/epic/web_map', self.receive, qos)

    def _sync_job(self):
        job = self.active_job()
        if job != self.job:
            self.job = job
            if job:
                self.latest = {'status': 'waiting', 'session': job[0], 'profile': job[1]}
                self.image_key = None
                self.last_received = -math.inf
            elif self.latest.get('image'):
                self.latest = {**self.latest, 'status': 'stopped'}
            else:
                self.latest = {'status': 'idle'}

    def snapshot(self):
        with self.lock:
            self._sync_job()
            if self.error:
                return {'status': 'error', 'error': self.error}
            if self.job and self.latest['status'] == 'live' and time.monotonic() - self.last_received > 2.5:
                return {**self.latest, 'status': 'waiting'}
            return self.latest

    def receive(self, msg):
        with self.lock:
            self._sync_job()
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
            if not self.job or stamp < self.job[2] or not -.1 <= time.time() - stamp < 2.:
                return
            width, height = msg.width, msg.height
            if not (0 < width <= 1024 and 0 < height <= 1024 and
                    len(msg.bitmap) == (width + 7) // 8 * height and
                    0 <= msg.cells <= width * height and
                    0 < len(msg.bounds_xyxy) and len(msg.bounds_xyxy) % 4 == 0 and
                    0 < len(msg.path_xy) <= 8192 and len(msg.path_xy) % 2 == 0 and
                    msg.cell > 0 and all(map(math.isfinite, (
                        msg.cell, msg.origin_x, msg.origin_y, msg.pose_x, msg.pose_y))) and
                    all(map(math.isfinite, msg.bounds_xyxy)) and all(map(math.isfinite, msg.path_xy))):
                return
            bitmap = bytes(msg.bitmap)
            key = (width, height, bitmap)
            image = self.latest.get('image') if key == self.image_key else png_mask(bitmap, width, height)
            path_values = (round(v, 3) for v in msg.path_xy)
            self.image_key = key
            self.last_received = time.monotonic()
            self.latest = dict(status='live', session=self.job[0], profile=self.job[1],
                width=width, height=height, cell=msg.cell, origin=(msg.origin_x, msg.origin_y),
                bounds=list(zip(*[iter(msg.bounds_xyxy)] * 4)),
                image=image, cells=msg.cells, path=list(zip(path_values, path_values)),
                pose=(round(msg.pose_x, 3), round(msg.pose_y, 3)))
