#!/usr/bin/env python3
"""Replay recorded sensor inputs through official EPIC, without flight hardware."""
import argparse
from array import array
from copy import deepcopy
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import signal
import socket
import sqlite3
import subprocess
import sys
import tempfile
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path as NavPath
import numpy as np
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2, PointField
from visualization_msgs.msg import Marker
import yaml

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "scripts"))
from epic_bag_viewer import decode_raw_cloud, pose_rows, project_points, stamp


def isolated():
    return (
        os.environ.get("ROS_LOCALHOST_ONLY") == "1"
        and {name for _, name in socket.if_nameindex()} == {"lo"}
        and not any(path for pattern in ("ttyACM*", "ttyUSB*", "serial")
                    for path in Path("/dev").glob(pattern))
    )


@dataclass
class Recording:
    events: list
    trigger: float
    alignment: PoseStamped
    poses: np.ndarray
    odom_topic: str


def load_recording(path, odom_topic="/argo/super/odom"):
    events = []
    trigger = None
    alignment = None
    topics = {
        odom_topic: Odometry,
        "/zav/epic/profile_transform": PoseStamped,
        "/epic/trigger": NavPath,
        "/livox/lidar": None,
    }
    for file in sorted(path.glob("*.db3")):
        with sqlite3.connect(f"file:{file}?mode=ro", uri=True) as db:
            ids = {i: name for i, name in db.execute("SELECT id,name FROM topics") if name in topics}
            marks = ",".join("?" for _ in ids)
            for t, i, data in db.execute(
                f"SELECT timestamp, topic_id, data FROM messages WHERE topic_id IN ({marks}) ORDER BY timestamp", tuple(ids)
            ):
                name = ids[i]
                if trigger is not None and t / 1e9 > trigger + 20.0:
                    break
                if name == "/epic/trigger" and trigger is None:
                    trigger = t / 1e9
                if name == "/zav/epic/profile_transform" and alignment is None:
                    alignment = deserialize_message(data, PoseStamped)
                if name != "/zav/epic/profile_transform":
                    events.append((t / 1e9, name, data))
    if not any(name == odom_topic for _, name, _ in events) or trigger is None or alignment is None:
        raise ValueError(f"Bag requires recorded LiDAR, {odom_topic}, trigger and fixed transform")
    return Recording(events, trigger, alignment, pose_rows(path), odom_topic)


class Replay:
    def __init__(self, node, recording, calibration):
        self.node = node
        self.rec = recording
        self.calibration = calibration
        self.odom = node.create_publisher(Odometry, recording.odom_topic, qos_profile_sensor_data)
        self.cloud = node.create_publisher(PointCloud2, "/epic/profile_cloud", qos_profile_sensor_data)
        self.trigger = node.create_publisher(NavPath, "/epic/trigger", 1)
        self.anchor = node.create_publisher(
            PoseStamped, "/zav/epic/profile_transform", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        )
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.view = self.path = self.last_odom = None
        self.viewpoints = []
        self.states, self.path_count = [], 0
        node.create_subscription(PoseStamped, "/epic/upstream_viewpoint", self.on_view, durable)
        node.create_subscription(NavPath, "/epic/profile_path", self.on_path, durable)
        node.create_subscription(Marker, "/epic/state", self.on_state, 10)

        p, q = recording.alignment.pose.position, recording.alignment.pose.orientation
        c, s = 1 - 2 * q.z * q.z, 2 * q.w * q.z
        self.rotation = np.array(((c, -s, 0.), (s, c, 0.), (0., 0., 1.)))
        self.translation = np.array((p.x, p.y, p.z))
        self.fields = [PointField(name=k, offset=i * 4, datatype=PointField.FLOAT32, count=1)
                       for i, k in enumerate(("x", "y", "z", "intensity"))]
        self.sent_clouds = 0

    def on_view(self, msg):
        if self.view is None:
            self.view = msg
        self.viewpoints.append(msg)

    def on_path(self, msg):
        if self.path is None:
            self.path = msg
        self.path_count += 1

    def on_state(self, msg):
        if not self.states or self.states[-1] != msg.text:
            self.states.append(msg.text)

    def send_anchor(self):
        msg = deepcopy(self.rec.alignment)
        msg.header.stamp = self.node.get_clock().now().to_msg()
        self.anchor.publish(msg)

    def input(self, name, raw, shift):
        if name == self.rec.odom_topic:
            msg = deserialize_message(raw, Odometry)
            use_stamp = stamp(msg) + shift
            self.last_odom = msg
            pub = self.odom
        elif name == "/epic/trigger":
            msg = deserialize_message(raw, NavPath)
            use_stamp = stamp(msg) + shift
            pub = self.trigger
        else:
            header, timebase, raw_points = decode_raw_cloud(raw)
            points = project_points(timebase, raw_points, self.rec.poses, self.calibration)
            if points is None or not len(points):
                return
            points[:, :3] = points[:, :3] @ self.rotation.T + self.translation
            msg = PointCloud2(header=header, height=1, width=len(points), fields=self.fields,
                              point_step=16, row_step=16 * len(points), is_dense=True,
                              data=array("B", points.tobytes()))
            use_stamp = stamp(msg) + shift
            pub = self.cloud
            self.sent_clouds += 1
            if self.sent_clouds % 2 == 0:
                self.send_anchor()
        ns = int(round(use_stamp * 1e9))
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 1_000_000_000)
        pub.publish(msg)

    def run(self, process):
        settle = time.monotonic() + 15.
        while time.monotonic() < settle and (
            self.cloud.get_subscription_count() < 1 or self.trigger.get_subscription_count() < 1
        ):
            if process.poll() is not None:
                raise AssertionError(f"Upstream EPIC exited with {process.returncode}")
            rclpy.spin_once(self.node, timeout_sec=.04)
        start = time.monotonic()
        zero = self.rec.events[0][0]
        shift = self.node.get_clock().now().nanoseconds / 1e9 - zero
        for t, name, data in self.rec.events:
            while time.monotonic() < start + t - zero:
                remaining = start + t - zero - time.monotonic()
                rclpy.spin_once(self.node, timeout_sec=min(.012, max(0., remaining)))
            if process.poll() is not None:
                raise AssertionError(f"Upstream EPIC exited with {process.returncode}")
            self.input(name, data, shift)
            rclpy.spin_once(self.node, timeout_sec=0.)
            if self.path is not None:
                break
        assert self.path is not None, (self.sent_clouds, self.states, self.view)
        assert self.path.header.frame_id == "world" and len(self.path.poses) >= 2
        xyz = lambda p: (p.x, p.y, p.z)
        coords = [xyz(p.pose.position) for p in self.path.poses]
        assert all(math.isfinite(x) for p in coords for x in p)
        assert all(math.dist(a, b) <= 1.001 for a, b in zip(coords, coords[1:]))
        # The path can correspond to a later viewpoint if the first one
        # could not be reached. Allow separately delivered DDS samples to catch up.
        deadline = time.monotonic() + .2
        while not any(math.dist(coords[-1], xyz(v.pose.position)) <= .05 for v in self.viewpoints):
            assert time.monotonic() < deadline, (coords[-1], self.viewpoints)
            rclpy.spin_once(self.node, timeout_sec=.02)
        assert self.last_odom is not None
        departure = xyz(self.last_odom.pose.pose.position)
        if self.rec.odom_topic == "/argo/super/odom":
            departure = self.rotation @ departure + self.translation
        assert math.dist(coords[0], departure) <= .5

        # Continue valid odometry and the same transform while withholding LiDAR.
        self.states.clear()
        deadline = time.monotonic() + 3.0
        while "CAUTION" not in self.states and time.monotonic() < deadline:
            self.send_anchor()
            self.last_odom.header.stamp = self.node.get_clock().now().to_msg()
            self.odom.publish(self.last_odom)
            rclpy.spin_once(self.node, timeout_sec=.03)
            time.sleep(.01)
        assert "CAUTION" in self.states, self.states
        before = self.path_count
        deadline = time.monotonic() + .4
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=.05)
        assert before == self.path_count, "Guide was published without fresh cloud data"
        return {"viewpoint": xyz(self.view.pose.position), "start": coords[0], "end": coords[-1],
                "vertices": len(coords), "cloud_frames": self.sent_clouds,
                "guide_length_m": round(sum(math.dist(a, b) for a, b in zip(coords, coords[1:])), 3),
                "first_view_after_recorded_trigger_s": round(stamp(self.view) - shift - self.rec.trigger, 3),
                "first_path_after_recorded_trigger_s": round(stamp(self.path) - shift - self.rec.trigger, 3),
                "cloud_loss_state": "CAUTION"}


def main():
    p = argparse.ArgumentParser()
    p.add_argument("bag", type=Path)
    p.add_argument("--config", default="frontier-first-floor-sim.yaml")
    p.add_argument("--profile-odom", action="store_true", help="Replay the Python profile odometry path for comparison")
    args = p.parse_args()
    if not isolated():
        p.error("Run in a device-free container with --network none and ROS_LOCALHOST_ONLY=1")
    share = Path(get_package_share_directory("epic_ros2"))
    config = share / "config" / args.config
    parameters = yaml.safe_load(config.read_text())["/**"]["ros__parameters"]
    super_share = Path(get_package_share_directory("zav_super"))
    common = yaml.safe_load((super_share / "config/common.yaml").read_text())
    super_profile = common
    if config.name == "frontier-first-floor-doorway.yaml":
        super_profile = yaml.safe_load((super_share / "config" / config.name).read_text())
    limits = super_profile["traj_opt"]["boundary"]
    map_config = super_profile["rog_map"]
    ceiling = parameters.get("hardware.virtual_ceil_height", map_config["virtual_ceil_height"])
    max_vel = min(common["traj_opt"]["boundary"]["max_vel"], limits["max_vel"])
    max_vel = min(max_vel, parameters.get("hardware.max_vel_cap", max_vel))
    calibration = yaml.safe_load(
        (ROOT / "src/zav_real_control/config/super_lio_mid360s.yaml").read_text()
    )["/**"]["ros__parameters"]["lio.extrinsic.lidar_imu"]
    odom_topic = "/epic/profile_odom" if args.profile_odom else "/argo/super/odom"
    recording = load_recording(args.bag, odom_topic)
    rclpy.init()
    node = rclpy.create_node("official_epic_bag_replay")
    try:
        with tempfile.TemporaryFile(mode="w+") as log:
            process = subprocess.Popen(
                ["ros2", "launch", "epic_ros2", "hardware.launch.py",
                 "backend:=upstream", f"upstream_direct_odom:={str(not args.profile_odom).lower()}", f"config:={config}",
                 f"flight_min:={parameters['flight_height.min_z']}",
                 f"flight_max:={parameters['flight_height.max_z']}",
                 f"world_floor:={map_config['virtual_ground_height'] + .2}",
                 f"world_ceiling:={ceiling - .5}", f"max_vel:={max_vel}",
                 f"max_acc:={limits['max_acc']}", f"max_jerk:={limits['max_jerk']}"],
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
            )
            try:
                result = Replay(node, recording, np.asarray(calibration, dtype=float)).run(process)
                print(json.dumps({"result": "PASS", "bag": str(args.bag), "odom_topic": odom_topic, **result}), flush=True)
            finally:
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=8.)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
                log.seek(0)
                print(log.read()[-8500:])
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
