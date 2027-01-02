#!/usr/bin/env python3
"""Lumirion VLP-16 scanner: lidar driver, head encoder/trigger bridge, live deskew,
cameras and (optionally) an MCAP recording for the offline colorizer.

    ros2 launch lumirion_vlp16 vlp16_scanner.launch.py
    ros2 launch lumirion_vlp16 vlp16_scanner.launch.py record:=true bag_dir:=~/bags
    ros2 launch lumirion_vlp16 vlp16_scanner.launch.py thermal:=false mono_format:=YUYV

Start scanning (head at ~2 rpm, camera every 30 deg):
    ros2 topic pub --once /motor_cmd std_msgs/String "{data: 't30'}"
    ros2 topic pub --once /motor_cmd std_msgs/String "{data: 'r'}"
"""

import os
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('lumirion_vlp16')
    vel_pc_share = get_package_share_directory('velodyne_pointcloud')
    rig_default = os.path.join(share, 'config', 'rig_vlp16.yaml')
    vlp_calib = os.path.join(vel_pc_share, 'params', 'VLP16db.yaml')

    args = [
        DeclareLaunchArgument('rig_file', default_value=rig_default),
        DeclareLaunchArgument('device_ip', default_value='192.168.1.201',
                              description='VLP-16 IP (factory default)'),
        DeclareLaunchArgument('lidar_rpm', default_value='600.0'),
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyTeensy',
                              description='Teensy USB serial (system/udev rule)'),
        DeclareLaunchArgument('baud_rate', default_value='115200'),
        DeclareLaunchArgument('deskew', default_value='true'),
        DeclareLaunchArgument('save_dir', default_value='',
                              description='write every live sweep as PLY here'),
        DeclareLaunchArgument('mono', default_value='true',
                              description='InnoMaker CAM-IMX296 on the Pi 5 CSI port'),
        DeclareLaunchArgument('mono_camera', default_value='0',
                              description='libcamera camera index or id'),
        DeclareLaunchArgument('mono_format', default_value='R8',
                              description='R8 (grey), YUYV or XRGB8888 for the colour module'),
        DeclareLaunchArgument('mono_width', default_value='1456'),
        DeclareLaunchArgument('mono_height', default_value='1088'),
        DeclareLaunchArgument('mono_gain', default_value='4.0',
                              description='AnalogueGain; exposure comes from the trigger pulse'),
        DeclareLaunchArgument('thermal', default_value='true',
                              description='analog thermal core via USB CVBS grabber'),
        DeclareLaunchArgument('thermal_device', default_value='/dev/thermal_cvbs'),
        DeclareLaunchArgument('thermal_width', default_value='720'),
        DeclareLaunchArgument('thermal_height', default_value='576',
                              description='576 for PAL, 480 for NTSC cores'),
        DeclareLaunchArgument('thermal_encoding', default_value='mono8',
                              description='mono8 for white/black-hot palettes, rgb8 otherwise'),
        DeclareLaunchArgument('record', default_value='false'),
        DeclareLaunchArgument('bag_dir', default_value=os.path.expanduser('~/bags')),
        DeclareLaunchArgument('thermal_record_topic', default_value='/thermal/image_raw',
                              description='/thermal/image_raw/compressed with '
                                          'image-transport-plugins to save disk'),
    ]
    L = LaunchConfiguration

    velodyne_driver = Node(
        package='velodyne_driver', executable='velodyne_driver_node', name='velodyne_driver',
        output='screen',
        parameters=[{'device_ip': L('device_ip'), 'model': 'VLP16', 'rpm': L('lidar_rpm'),
                     'frame_id': 'velodyne', 'port': 2368, 'gps_time': False,
                     'timestamp_first_packet': False}],
    )
    velodyne_transform = Node(
        package='velodyne_pointcloud', executable='velodyne_transform_node',
        name='velodyne_transform', output='screen',
        parameters=[{'calibration': vlp_calib, 'model': 'VLP16', 'min_range': 0.4,
                     'max_range': 130.0, 'organize_cloud': False, 'fixed_frame': '',
                     'target_frame': ''}],
    )
    encoder = Node(
        package='encoder_bridge', executable='encoder_node', name='encoder_node',
        output='screen', respawn=True, respawn_delay=5.0,
        parameters=[{'serial_port': L('serial_port'), 'baud_rate': L('baud_rate'),
                     'max_rpm': 40.0}],
    )
    deskew = Node(
        package='lumirion_vlp16', executable='deskew_node', name='vlp16_deskew',
        output='screen', condition=IfCondition(L('deskew')),
        parameters=[{'rig_file': L('rig_file'), 'save_dir': L('save_dir')}],
    )
    # Trigger mode: the IMX296 exposes for the Teensy pulse width, so auto exposure
    # is off. use_node_time stamps frames with ROS time (libcamera's sensor stamps
    # are CLOCK_MONOTONIC); frames are paired to trigger records offline anyway.
    # FrameDurationLimits up to 2 s keeps the pipeline from timing out between triggers.
    mono = Node(
        package='camera_ros', executable='camera_node', name='camera_mono', output='screen',
        condition=IfCondition(L('mono')),
        parameters=[{'camera': L('mono_camera'), 'format': L('mono_format'),
                     'width': L('mono_width'), 'height': L('mono_height'),
                     'role': 'video', 'frame_id': 'camera_mono_optical',
                     'use_node_time': True, 'AeEnable': False,
                     'AnalogueGain': L('mono_gain'),
                     'FrameDurationLimits': [16667, 2000000]}],
    )
    # v4l2_camera publishes the relative topics image_raw and camera_info, so the
    # namespace puts them on /thermal/... where the rig file and the recorder look.
    # A list of substitutions is concatenated into one string; image_size has to
    # be evaluated as a YAML list to become the integer pair the driver expects.
    thermal = Node(
        package='v4l2_camera', executable='v4l2_camera_node', name='camera', namespace='thermal',
        output='screen', condition=IfCondition(L('thermal')),
        parameters=[{'video_device': L('thermal_device'),
                     'image_size': ParameterValue(
                         ['[', L('thermal_width'), ', ', L('thermal_height'), ']']),
                     'pixel_format': 'YUYV', 'output_encoding': L('thermal_encoding'),
                     'camera_frame_id': 'camera_thermal_optical'}],
    )
    record = ExecuteProcess(
        condition=IfCondition(L('record')),
        cmd=['ros2', 'bag', 'record', '-s', 'mcap', '-o',
             PathJoinSubstitution([L('bag_dir'), time.strftime('scan_%Y%m%d_%H%M%S')]),
             '/velodyne_packets', '/velodyne_points',
             '/rotating_platform/joint_state', '/rotating_platform/camera_trigger',
             '/rotating_platform/angle',
             '/camera_mono/image_raw', '/camera_mono/camera_info',
             L('thermal_record_topic'), '/tf', '/tf_static'],
        output='screen',
    )
    return LaunchDescription(args + [velodyne_driver, velodyne_transform, encoder, deskew,
                                     mono, thermal, record])
