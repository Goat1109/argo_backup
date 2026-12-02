#!/usr/bin/env python3
"""Front Basler USB3 camera with the existing recording and preview topics."""

import ctypes
import errno
import json
import os
import re
from pathlib import Path
from threading import Condition, Thread
import time

from ament_index_python.packages import get_package_prefix
import cv2
from pypylon import genicam, pylon
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String


class CameraTransport:
    def __init__(self):
        lib = (Path(get_package_prefix('mvs_ros2_driver')) / 'lib' / 'mvs_ros2_driver'
               / 'libargo_camera_preview.so')
        self.lib = ctypes.CDLL(str(lib))
        image_args = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_size_t,
                      ctypes.c_int32, ctypes.c_uint32]
        size_arg = ctypes.POINTER(ctypes.c_size_t)
        self.lib.argo_camera_open.argtypes = []
        self.lib.argo_camera_open.restype = ctypes.c_void_p
        self.lib.argo_camera_jpeg.argtypes = [*image_args, size_arg]
        self.lib.argo_camera_jpeg.restype = ctypes.c_void_p
        self.lib.argo_camera_rgb.argtypes = [*image_args, ctypes.c_uint32, ctypes.c_uint32, size_arg]
        self.lib.argo_camera_rgb.restype = ctypes.c_void_p
        self.lib.argo_preview_frame.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_size_t]
        self.lib.argo_preview_frame.restype = None
        self.lib.argo_camera_close.argtypes = [ctypes.c_void_p]
        self.lib.argo_camera_close.restype = None
        self.handle = self.lib.argo_camera_open()
        if not self.handle:
            raise RuntimeError('Could not initialize camera message transport')

    def serialize(self, function, data, stamp, *dimensions):
        length = ctypes.c_size_t()
        address = function(self.handle, data, len(data), stamp.sec, stamp.nanosec,
                           *dimensions, ctypes.byref(length))
        if not address:
            raise RuntimeError('Could not serialize the camera image')
        # Only the publishing thread serializes and copies into the ROS bytes object.
        return ctypes.string_at(address, length.value)

    def jpeg(self, publisher, data, stamp):
        publisher.publish(self.serialize(self.lib.argo_camera_jpeg, data, stamp))
        self.lib.argo_preview_frame(self.handle, data, len(data))

    def rgb(self, publisher, image, stamp):
        height, width = image.shape[:2]
        publisher.publish(self.serialize(self.lib.argo_camera_rgb, image.tobytes(), stamp, width, height))

    def close(self):
        self.lib.argo_camera_close(self.handle)


class BaslerDiagnostics:
    STREAM_STATS = (
        'Statistic_Total_Buffer_Count', 'Statistic_Failed_Buffer_Count',
        'Statistic_Buffer_Underrun_Count', 'Statistic_Failed_Packet_Count',
        'Statistic_Missed_Frame_Count', 'Statistic_Resynchronization_Count',
        'Statistic_Last_Failed_Buffer_Status', 'Statistic_Last_Failed_Buffer_Status_Text',
    )
    USB_EVENTS = re.compile(
        r'\b(reset|disconnect|new .*usb device|error|over.current|timeout|failure|abort|not responding)\b',
        re.IGNORECASE,
    )

    def __init__(self, node):
        self.node = node
        self.publisher = node.create_publisher(String, '/camera/front/diagnostics', 50)
        self.counts = dict(grabbed=0, failed_grabs=0, jpeg_published=0,
                           jpeg_queue_overwrites=0, jpeg_errors=0)
        self.usb_device = None
        self.host_controller = None
        self.kernel_fd = None
        self.kernel_status = 'unavailable'
        self.session = 0
        self.last_capture = None
        self.last_jpeg_stamp_ns = None
        self.jpeg_latency_ms = None
        self.outage = False
        self.next_status = self.next_usb = self.next_grab_report = 0.
        self.gap_limit = max(.1, 3. / node.fps)
        try:
            self.kernel_fd = os.open('/dev/kmsg', os.O_RDONLY | os.O_NONBLOCK | os.O_CLOEXEC)
            os.lseek(self.kernel_fd, 0, os.SEEK_END)
            self.kernel_status = 'active'
        except OSError as error:
            self.close()
            self.kernel_status = f'errno {error.errno}'

    def close(self):
        if self.kernel_fd is not None:
            os.close(self.kernel_fd)
            self.kernel_fd = None

    def identify_usb(self):
        for path in Path('/sys/bus/usb/devices').glob('*/serial'):
            try:
                if path.read_text().strip() == self.node.serial:
                    self.usb_device = path.parent
                    self.host_controller = next((part for part in path.resolve().parts if 'xhci' in part), None)
                    return
            except OSError:
                continue

    def usb_state(self):
        state = {'kernel_reader': self.kernel_status}
        if self.usb_device is not None:
            state.update(port=self.usb_device.name, host_controller=self.host_controller,
                         present=self.usb_device.exists())
            for field in ('busnum', 'devnum', 'speed'):
                try:
                    state[field] = (self.usb_device/field).read_text().strip()
                except OSError:
                    pass
        return state

    def emit(self, event, **fields):
        payload = dict(event=event, stamp_ns=self.node.get_clock().now().nanoseconds,
                       serial=self.node.serial, capture_session=self.session, **fields)
        try:
            self.publisher.publish(String(data=json.dumps(payload, separators=(',', ':'))))
        except Exception:
            # A diagnostic publisher failure must not interrupt image capture.
            pass

    def kernel_event(self, record):
        header, sep, body = record.partition(';')
        if not sep or self.usb_device is None:
            return
        line = body.split('\n', 1)[0]
        port = f'usb {self.usb_device.name}:'
        controller = f'{self.host_controller}:' if self.host_controller else None
        if not self.USB_EVENTS.search(line) or (port not in line and (controller is None or controller not in line)):
            return
        parts = header.split(',')
        if len(parts) >= 3 and parts[2].isdigit():
            self.emit('usb_kernel', usb=self.usb_state(), kernel_mono_us=int(parts[2]),
                      observed_mono_us=time.monotonic_ns()//1000, message=line[:300])

    def poll_kernel(self):
        if self.kernel_fd is None:
            return
        for _ in range(64):
            try:
                record = os.read(self.kernel_fd, 8192)
            except BlockingIOError:
                return
            except OSError as error:
                if error.errno == errno.EPIPE:
                    self.emit('usb_kernel_overrun')
                    continue
                self.close()
                self.kernel_status = f'errno {error.errno}'
                self.emit('usb_kernel_unavailable', usb=self.usb_state())
                return
            if not record:
                return
            self.kernel_event(record.decode(errors='replace'))

    def snapshot(self, event, camera=None, **fields):
        stream = {}
        removed = None
        if camera is not None:
            try:
                removed = camera.IsCameraDeviceRemoved()
                node_map = camera.GetStreamGrabberNodeMap()
                for key in self.STREAM_STATS:
                    item = node_map.GetNode(key)
                    if item is not None and genicam.IsReadable(item):
                        stream[key] = item.GetValue()
            except (AttributeError, genicam.GenericException, RuntimeError):
                pass
        self.poll_kernel()
        self.emit(event, counts=self.counts.copy(), usb=self.usb_state(),
                  pylon=stream, device_removed=removed, jpeg_latency_ms=self.jpeg_latency_ms, **fields)

    def opened(self, camera):
        self.poll_kernel()
        self.identify_usb()
        self.session += 1
        self.snapshot('capture_opened', camera)
        self.next_status = time.monotonic() + 5.

    def received(self, now, camera, jpeg_subscribed):
        self.counts['grabbed'] += 1
        if not jpeg_subscribed:
            self.last_jpeg_stamp_ns = None
        gap = now-self.last_capture if self.last_capture is not None else None
        self.last_capture = now
        if self.outage or (gap is not None and gap >= self.gap_limit):
            event = 'capture_recovered' if self.outage else 'capture_gap'
            self.snapshot(event, camera, gap_ms=round(gap*1000, 1) if gap is not None else None)
            self.outage = False
        if now >= self.next_status:
            self.snapshot('capture_status', camera, jpeg_subscribed=jpeg_subscribed)
            self.next_status = now+5.
        elif now >= self.next_usb:
            self.poll_kernel()
            self.next_usb = now+.5

    def grab_failed(self, camera, grab, failures):
        self.counts['failed_grabs'] += 1
        info = {'error_code': f'0x{grab.GetErrorCode() & 0xffffffff:08X}',
                'description': grab.GetErrorDescription(), 'consecutive_failures': failures}
        now = time.monotonic()
        if now >= self.next_grab_report or failures == 3:
            self.snapshot('grab_failed', camera, **info)
            self.next_grab_report = now+1.
        return info

    def published_jpeg(self, stamp):
        self.counts['jpeg_published'] += 1
        stamped = stamp.sec*10**9+stamp.nanosec
        previous = self.last_jpeg_stamp_ns
        self.last_jpeg_stamp_ns = stamped
        self.jpeg_latency_ms = round((self.node.get_clock().now().nanoseconds-stamped)*1e-6, 1)
        if previous is not None and (stamped-previous)*1e-9 >= self.gap_limit:
            self.emit('jpeg_gap', last_frame_stamp_ns=previous, frame_stamp_ns=stamped,
                      gap_ms=round((stamped-previous)*1e-6, 1), counts=self.counts.copy(),
                      jpeg_latency_ms=self.jpeg_latency_ms)

    def fault(self, event, error, camera=None):
        self.outage = True
        self.snapshot(event, camera, error_type=type(error).__name__, description=str(error)[:500])


class BaslerCamera(Node):
    def __init__(self):
        super().__init__('basler_camera')
        self.serial = self.declare_parameter('serial_number', '').value
        self.fps = self.declare_parameter('fps', 30.0).value
        self.raw_fps = self.declare_parameter('raw_fps', 10.0).value
        self.jpeg_quality = self.declare_parameter('jpeg_quality', 85).value
        self.exposure_limit = self.declare_parameter('exposure_limit_us', 10000.0).value
        if not self.serial or self.fps <= 0 or self.raw_fps <= 0:
            raise ValueError('a camera serial and positive frame rates are required')

        self.raw_publisher = self.create_publisher(Image, '/camera/image_raw', 10)
        self.jpeg_publisher = self.create_publisher(CompressedImage, '/camera/full/image_raw/compressed', 5)
        self.transport = CameraTransport()
        self.diagnostics = BaslerDiagnostics(self)
        self.condition = Condition()
        self.pending = None
        self.closed = False
        self.worker = Thread(target=self.publish_images, name='basler-image-publish')
        self.worker.start()

    def configure(self, camera):
        camera.TriggerSelector.Value = 'FrameStart'
        camera.TriggerMode.Value = 'Off'
        camera.AcquisitionMode.Value = 'Continuous'
        camera.OffsetX.Value = 0
        camera.OffsetY.Value = 0
        camera.Width.Value = 1280
        camera.Height.Value = 1024
        # Sending the Bayer mosaic keeps USB traffic at one byte per pixel.
        camera.PixelFormat.Value = 'BayerBG8'
        camera.AcquisitionFrameRateEnable.Value = True
        camera.AcquisitionFrameRate.Value = self.fps
        camera.ExposureMode.Value = 'Timed'
        camera.ExposureAuto.Value = 'Off'
        camera.ExposureTime.Value = min(camera.ExposureTime.Value, self.exposure_limit)
        camera.AutoFunctionROISelector.Value = 'ROI1'
        camera.AutoFunctionROIUseBrightness.Value = True
        camera.AutoExposureTimeLowerLimit.Value = 500.0
        camera.AutoExposureTimeUpperLimit.Value = self.exposure_limit
        camera.ExposureAuto.Value = 'Continuous'
        camera.GainAuto.Value = 'Continuous'

    def capture(self, camera):
        camera.StartGrabbing(pylon.GrabStrategy_LatestImageOnly)
        self.diagnostics.opened(camera)
        model = camera.GetDeviceInfo().GetModelName()
        self.get_logger().info(
            f'{model} ({self.serial}) front capture 1280x1024 BayerBG8, '
            f'camera rate {camera.ResultingFrameRate.Value:.2f} fps, exposure {camera.ExposureTime.Value:.0f} us'
        )
        raw_period = 1.0 / self.raw_fps
        raw_at = time.monotonic()
        failures = 0
        while rclpy.ok() and camera.IsGrabbing():
            with camera.RetrieveResult(1000, pylon.TimeoutHandling_ThrowException) as grab:
                if not grab.GrabSucceeded():
                    failures += 1
                    info = self.diagnostics.grab_failed(camera, grab, failures)
                    if failures == 3:
                        raise RuntimeError(info["description"])
                    continue
                failures = 0

                want_jpeg = self.jpeg_publisher.get_subscription_count() > 0
                now = time.monotonic()
                self.diagnostics.received(now, camera, want_jpeg)
                want_raw = now >= raw_at and self.raw_publisher.get_subscription_count() > 0
                if not (want_jpeg or want_raw):
                    continue
                if want_raw:
                    raw_at = now + raw_period if now - raw_at > raw_period else raw_at + raw_period
                stamp = self.get_clock().now().to_msg()
                bayer = grab.GetArray()
                with self.condition:
                    raw_pending = self.pending is not None and self.pending[2]
                    if self.pending is not None and self.pending[3]:
                        self.diagnostics.counts["jpeg_queue_overwrites"] += 1
                    self.pending = (bayer, stamp, want_raw or raw_pending, want_jpeg)
                    self.condition.notify()

    def publish_images(self):
        while True:
            with self.condition:
                self.condition.wait_for(lambda: self.closed or self.pending is not None)
                if self.closed:
                    return
                bayer, stamp, publish_raw, publish_jpeg = self.pending
                self.pending = None

            if not rclpy.ok():
                return
            jpeg_pending = publish_jpeg
            try:
                # This OpenCV version names its BGGR-to-BGR conversion BayerRG2BGR.
                bgr = cv2.cvtColor(bayer, cv2.COLOR_BayerRG2BGR)
                if publish_jpeg:
                    success, encoded = cv2.imencode(
                        '.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality]
                    )
                    if success:
                        self.transport.jpeg(self.jpeg_publisher, encoded.tobytes(), stamp)
                        self.diagnostics.published_jpeg(stamp)
                    else:
                        self.diagnostics.counts["jpeg_errors"] += 1
                    jpeg_pending = False
                if publish_raw:
                    small = cv2.resize(bgr, (640, 512), interpolation=cv2.INTER_AREA)
                    rgb = cv2.cvtColor(small, cv2.COLOR_BGR2RGB)
                    self.transport.rgb(self.raw_publisher, rgb, stamp)
            except Exception as error:
                if jpeg_pending:
                    self.diagnostics.counts["jpeg_errors"] += 1
                if rclpy.ok():
                    self.get_logger().error(f'Camera publish failed: {error}', throttle_duration_sec=5.0)

    def run(self):
        factory = pylon.TlFactory.GetInstance()
        self.diagnostics.identify_usb()
        while rclpy.ok():
            entered = False
            try:
                device = next((entry for entry in factory.EnumerateDevices()
                               if entry.GetSerialNumber() == self.serial
                               and entry.GetDeviceClass() == 'BaslerUsb'), None)
                if device is None:
                    raise RuntimeError(f'Basler USB camera {self.serial} is unavailable')
                with pylon.InstantCamera(factory.CreateDevice(device)) as camera:
                    entered = True
                    try:
                        self.configure(camera)
                        self.capture(camera)
                        if rclpy.ok():
                            self.diagnostics.fault("capture_stopped", RuntimeError("acquisition stopped"), camera)
                    except (genicam.GenericException, RuntimeError) as error:
                        if rclpy.ok():
                            self.diagnostics.fault("capture_error", error, camera)
                        raise
            except (genicam.GenericException, RuntimeError) as error:
                if rclpy.ok():
                    if not entered:
                        self.diagnostics.fault("camera_unavailable", error)
                    self.get_logger().warning(f'{error}; reconnecting', throttle_duration_sec=5.0)
                    time.sleep(2.0)

    def close(self):
        with self.condition:
            self.closed = True
            self.condition.notify()
        self.worker.join()
        self.diagnostics.close()
        self.transport.close()


def main():
    cv2.setNumThreads(2)
    rclpy.init()
    camera = None
    try:
        camera = BaslerCamera()
        camera.run()
    except KeyboardInterrupt:
        pass
    finally:
        if camera is not None:
            camera.close()
            camera.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
