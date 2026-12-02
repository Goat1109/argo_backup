"""Proxy already encoded camera frames from the local recorder path."""
import os
import socket
import struct
import threading
import time
from pathlib import Path


class CameraPreview:
    MAX_FRAME = 8 * 1024 * 1024
    BOUNDARY = 'argo-camera-frame'

    def __init__(self, socket_suffix=''):
        self.socket_suffix = socket_suffix
        self.viewer = threading.Lock()
        self.last_frame = float('-inf')

    def snapshot(self):
        return {'fresh': self.viewer.locked() and time.monotonic() - self.last_frame < 1.8}

    @staticmethod
    def _read_exact(source, size):
        data = bytearray(size)
        remaining = memoryview(data)
        while remaining:
            count = source.recv_into(remaining)
            if not count:
                raise EOFError('camera preview ended')
            remaining = remaining[count:]
        return data

    def _frame(self, source):
        size, = struct.unpack('!I', self._read_exact(source, 4))
        if not 3 < size <= self.MAX_FRAME:
            raise ValueError('invalid JPEG size')
        frame = self._read_exact(source, size)
        if not frame.startswith(b'\xff\xd8\xff'):
            raise ValueError('invalid JPEG payload')
        return frame

    def stream(self, handler, token, *, framed=False):
        handler.close_connection = True
        if handler.app.demo:
            handler.reply(503, {'error': '실제 카메라 녹화가 필요합니다.'})
            return
        if not self.viewer.acquire(blocking=False):
            handler.reply(409, {'error': '카메라 영상을 이미 표시하고 있습니다.'})
            return
        try:
            self.last_frame = float('-inf')
            domain = os.environ.get('ROS_DOMAIN_ID') or '0'
            path = Path('/tmp') / f'argo-camera-preview-{os.getuid()}' / f'{domain}{self.socket_suffix}.sock'
            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as source:
                source.settimeout(1.6)
                try:
                    source.connect(str(path))
                    frame = self._frame(source)
                except (OSError, EOFError, ValueError):
                    handler.reply(503, {'error': '녹화용 카메라 프레임 수신 대기'})
                    return
                handler.connection.settimeout(1.0)
                content_type = ('application/octet-stream' if framed else
                                f'multipart/x-mixed-replace; boundary={self.BOUNDARY}')
                handler.send_headers(200, None, content_type)
                check_session = time.monotonic()
                while True:
                    now = time.monotonic()
                    if now >= check_session:
                        current, session = handler.app.auth.session(handler.headers_in('Cookie'))
                        if current != token or not session:
                            return
                        check_session = now + 2.
                    if framed:
                        handler.wfile.write(struct.pack('!I', len(frame)))
                        handler.wfile.write(frame)
                    else:
                        head = (f'--{self.BOUNDARY}\r\nContent-Type: image/jpeg\r\n'
                                f'Content-Length: {len(frame)}\r\n\r\n').encode('ascii')
                        handler.wfile.write(head)
                        handler.wfile.write(frame)
                        handler.wfile.write(b'\r\n')
                    self.last_frame = time.monotonic()
                    frame = self._frame(source)
        except (OSError, EOFError, ValueError):
            # Camera stoppage or a disconnected/slow viewer ends this stream.
            pass
        finally:
            self.last_frame = float('-inf')
            self.viewer.release()
