import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

def generate_launch_description():
    pkg_dir = get_package_share_directory('mvs_ros2_driver')
    default_config = os.path.join(pkg_dir, 'config', 'zenith_camera.yaml')

    config_file = LaunchConfiguration('config_file')

    declare_config_arg = DeclareLaunchArgument(
        'config_file',
        default_value=default_config,
        description='Path to camera config YAML file'
    )

    backend = LaunchConfiguration('front_camera_backend')
    hikrobot = Node(
        package='mvs_ros2_driver',
        executable='mvs_camera_node',
        name='mvs_camera',
        arguments=[config_file, '--ros-args', '--log-level', 'info'],
        respawn=True,
        respawn_delay=1.0,
        output='screen',
        condition=IfCondition(PythonExpression(["'", backend, "' == 'hikrobot'"])),
    )

    # On the Argo container, keep the vendor wheel in the mounted workspace.
    vendor = next((parent / '.deps/pypylon' for parent in Path(pkg_dir).resolve().parents
                   if (parent / '.deps/pypylon/pypylon').is_dir()), None)
    vendor_env = ({'PYTHONPATH': os.pathsep.join(filter(None, (str(vendor), os.getenv('PYTHONPATH'))))}
                  if vendor else {})
    basler = Node(
        package='mvs_ros2_driver',
        executable='basler_camera_node',
        name='basler_camera',
        parameters=[os.path.join(pkg_dir, 'config', 'basler_camera.yaml')],
        additional_env=vendor_env,
        respawn=True,
        respawn_delay=2.0,
        output='screen',
        condition=IfCondition(PythonExpression(["'", backend, "' == 'basler'"])),
    )

    rear_camera = LaunchConfiguration('rear_camera')
    rear_camera_device = LaunchConfiguration('rear_camera_device')
    return LaunchDescription([
        declare_config_arg,
        DeclareLaunchArgument('front_camera_backend', default_value='basler',
                              choices=['basler', 'hikrobot'], description='Front USB camera driver'),
        DeclareLaunchArgument('rear_camera', default_value='true',
                              description='Enable the rear USB camera for recording'),
        DeclareLaunchArgument('rear_camera_device',
                              default_value='/dev/v4l/by-id/usb-Sunplus_IT_Co_FHD_Camera-video-index0',
                              description='V4L2 capture path for the rear camera'),
        basler,
        hikrobot,
        Node(package='mvs_ros2_driver', executable='rear_camera_node', name='rear_camera',
             parameters=[{'device': rear_camera_device}], condition=IfCondition(rear_camera),
             respawn=True, respawn_delay=2.0, output='screen'),
    ])
