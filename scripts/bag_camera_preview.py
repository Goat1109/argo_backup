"""Decode full-resolution bag JPEGs for the existing RViz Image display."""
import sys
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image


def main():
    metadata = yaml.safe_load((Path(sys.argv[1]) / 'metadata.yaml').read_text())
    topics = {t['topic_metadata']['name'] for t in
              metadata['rosbag2_bagfile_information']['topics_with_message_count']
              if t['message_count']}
    source = '/camera/full/image_raw/compressed'
    if source not in topics or '/camera/image_raw' in topics:
        return
    rclpy.init(args=[])
    node = rclpy.create_node('bag_camera_preview')
    pub = node.create_publisher(Image, '/camera/image_raw', qos_profile_sensor_data)

    def decode(msg):
        if not pub.get_subscription_count():
            return
        pixels = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if pixels is None:
            node.get_logger().warning('Invalid JPEG in recorded camera stream')
            return
        height, width = pixels.shape[:2]
        pub.publish(Image(header=msg.header, height=height, width=width, encoding='bgr8',
                          step=3 * width, data=pixels.tobytes()))

    node.create_subscription(CompressedImage, source, decode, 5)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
