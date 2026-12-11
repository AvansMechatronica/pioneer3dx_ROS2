# Launch file for the Slamtec RPLidar A1 on the Pioneer P3-DX.
#
# Requires: sudo apt install ros-jazzy-rplidar-ros
# Device:   /dev/rplidar (udev symlink, see config/udev/99-rplidar.rules)
#
# Publishes sensor_msgs/LaserScan on /scan in frame 'laser_scan'. A static
# transform laser -> laser_scan rotates the scan by 'yaw' degrees (default 0).
# The 'laser' link in the URDF already has yaw pi (A1M8 motor pointing backwards),
# so base_link -> laser_scan is pi in total, the same as before (pi/2 + 90 deg).
# The 'laser' frame is defined in p3dx_description/urdf/p3dx.urdf.xacro
# (rplidar macro), so the TF base_link -> laser comes from robot_state_publisher.
#
# Usage:
#   ros2 launch p3dx_bringup lidar.launch.py
#   ros2 launch p3dx_bringup lidar.launch.py serial_port:=/dev/ttyUSB0
#   ros2 launch p3dx_bringup lidar.launch.py yaw:=-90

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    serial_port = LaunchConfiguration('serial_port')
    serial_baudrate = LaunchConfiguration('serial_baudrate')
    frame_id = LaunchConfiguration('frame_id')
    scan_frame_id = LaunchConfiguration('scan_frame_id')
    yaw = LaunchConfiguration('yaw')
    inverted = LaunchConfiguration('inverted')
    angle_compensate = LaunchConfiguration('angle_compensate')
    scan_mode = LaunchConfiguration('scan_mode')
    scan_topic = LaunchConfiguration('scan_topic')

    return LaunchDescription([
        DeclareLaunchArgument(
            'serial_port', default_value='/dev/rplidar',
            description='Serial port of the RPLidar (udev symlink /dev/rplidar)'),
        DeclareLaunchArgument(
            'serial_baudrate', default_value='115200',
            description='Baudrate (A1/A2: 115200)'),
        DeclareLaunchArgument(
            'frame_id', default_value='laser',
            description='Parent frame, must match the lidar link in the URDF'),
        DeclareLaunchArgument(
            'scan_frame_id', default_value='laser_scan',
            description='Frame id of the published scan (child of frame_id)'),
        DeclareLaunchArgument(
            'yaw', default_value='0',
            description='Rotation of the scan around z in degrees (counterclockwise)'),
        DeclareLaunchArgument(
            'inverted', default_value='false',
            description='Set true if the lidar is mounted upside down'),
        DeclareLaunchArgument(
            'angle_compensate', default_value='true',
            description='Angle compensation (fixed number of samples per scan)'),
        DeclareLaunchArgument(
            'scan_mode', default_value='',
            description='Scan mode, empty = lidar default (A1: Standard, Express, Boost)'),
        DeclareLaunchArgument(
            'scan_topic', default_value='/scan',
            description='LaserScan output topic'),

        Node(
            package='rplidar_ros',
            executable='rplidar_composition',
            name='rplidar_node',
            output='screen',
            respawn=True,
            respawn_delay=2.0,
            parameters=[{
                'channel_type': 'serial',
                'serial_port': serial_port,
                'serial_baudrate': ParameterValue(serial_baudrate, value_type=int),
                'frame_id': scan_frame_id,
                'inverted': ParameterValue(inverted, value_type=bool),
                'angle_compensate': ParameterValue(angle_compensate, value_type=bool),
                'scan_mode': scan_mode,
            }],
            remappings=[('scan', scan_topic)],
        ),

        # Rotate the scan relative to the URDF lidar link
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='laser_scan_tf',
            output='screen',
            arguments=[
                '--frame-id', frame_id,
                '--child-frame-id', scan_frame_id,
                '--yaw', PythonExpression(['str(math.radians(float(', yaw, ')))']),
            ],
        ),
    ])
