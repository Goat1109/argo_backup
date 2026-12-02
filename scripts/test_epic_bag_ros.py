#!/usr/bin/env python3
"""Actual rosbag QoS and late-join check in a device/network-isolated container."""
import json,os,signal,socket,sqlite3,subprocess,tempfile,time,shutil
from pathlib import Path
assert os.environ.get('ROS_DOMAIN_ID')=='218' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
assert all(n=='lo' for _,n in socket.if_nameindex())
assert not list(Path('/dev').glob('ttyACM*'))+list(Path('/dev').glob('ttyUSB*'))
import rclpy,yaml
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy,qos_profile_sensor_data
from std_msgs.msg import String
from sensor_msgs.msg import Imu
from geometry_msgs.msg import PoseStamped
rclpy.init();node=rclpy.create_node('offline_epic_bag_check')
retained=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
state=node.create_publisher(String,'/zav/epic/status',retained)
journal=node.create_publisher(String,'/zav/super/planner_status',retained)
journal.publish(String(data='retained-planner-event-before-record'))
frame=node.create_publisher(PoseStamped,'/zav/epic/profile_transform',retained)
imu=node.create_publisher(Imu,'/livox/imu',qos_profile_sensor_data)
rates=node.create_publisher(String,'/zav_real/fc_rate_samples',qos_profile_sensor_data)
state.publish(String(data='retained-before-record'))
p=PoseStamped();p.header.frame_id='epic_profile';p.pose.position.x=12.3;p.pose.orientation.w=1.;frame.publish(p)
with tempfile.TemporaryDirectory() as temp:
    root=Path(temp);(root/'scripts').mkdir()
    for name in ('run_bag.sh','bag_epic_qos.yaml'):shutil.copy2(Path(__file__).parent/name,root/'scripts'/name)
    log=(root/'record.log').open('w+')
    recorder=subprocess.Popen(['bash',str(root/'scripts/run_bag.sh'),'epic'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    try:
        end=time.monotonic()+5.
        while time.monotonic()<end:
            msg=Imu();msg.header.stamp=node.get_clock().now().to_msg();msg.angular_velocity.x=.123;imu.publish(msg)
            rates.publish(String(data='{"message":"ATTITUDE","fc_boot_ms":1000,"rates_frd_rad_s":[0,0.25,0]}'))
            rclpy.spin_once(node,timeout_sec=.02)
        assert recorder.poll() is None,'recorder exited early'
    finally:
        os.killpg(recorder.pid,signal.SIGINT)
        try:recorder.wait(timeout=10)
        except subprocess.TimeoutExpired:os.killpg(recorder.pid,signal.SIGTERM);recorder.wait(timeout=5)
        log.seek(0);print(log.read()[-1800:])
    bags=list((root/'bags').glob('epic_debug_*'));assert len(bags)==1
    meta=yaml.safe_load((bags[0]/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    counts={x['topic_metadata']['name']:x['message_count'] for x in meta['topics_with_message_count']}
    assert counts.get('/zav_real/fc_rate_samples',0)>30,counts
    assert counts.get('/livox/imu',0)>30,counts
    assert counts.get('/zav/epic/status',0)>=1,counts
    assert counts.get('/zav/epic/profile_transform',0)>=1,counts
    assert counts.get('/zav/super/planner_status',0)>=1,counts
    print('PASS: actual epic recorder, best-effort IMU, pre-existing retained EPIC status/transform, SIGINT metadata flush',counts)
node.destroy_node();rclpy.shutdown()
