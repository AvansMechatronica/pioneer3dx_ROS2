# Copyright (c) 2021 Juan Miguel Jimeno/Adapted (2025) by Gerard Harkema for Avans usage
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http:#www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# Robot bringup: runs on the Raspberry Pi 5 on the robot (see system overview).
#
# Starts:
#   - micro_ros_agent        micro-ROS board <-> ROS 2, serial over USB (/dev/ttyACM0)
#   - robot_state_publisher  URDF -> /tf, /robot_description
#   - ekf_filter_node        /odom/unfiltered (+ /imu/data) -> /odom + tf odom->base_footprint
#   - rplidar_node           RPLidar A1 on the Pi USB -> /scan
#
# The status monitor GUI, SLAM/Nav2 and RViz run on the development computer:
#   ros2 launch p3dx_bringup laptop.launch.py
#
# Usage:
#   ros2 launch p3dx_bringup bringup.launch.py
#   ros2 launch p3dx_bringup bringup.launch.py lidar:=false
#   ros2 launch p3dx_bringup bringup.launch.py use_imu:=true

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def launch_setup(context, *args, **kwargs):
    """Executed at runtime when the launch context exists."""
    use_sim_time = False
    use_imu_value = LaunchConfiguration('use_imu').perform(context)
    bringup_launch_dir = os.path.join(
        get_package_share_directory('p3dx_bringup'), 'launch')

    # EKF: wheel odometry only, or wheel odometry + IMU gyro (use_imu:=true,
    # needs firmware built with -DINCLUDE_IMU)
    ekf_config_file = 'ekf_w_imu.yaml' if use_imu_value == 'true' else 'ekf.yaml'
    ekf_config_path = PathJoinSubstitution(
        [FindPackageShare('p3dx_base'), 'config', ekf_config_file]
    )

    description_launch_path = os.path.join(
        get_package_share_directory('p3dx_description'), 'launch', 'description.launch.py'
    )

    # micro-ROS agent: serial over USB to the micro-ROS board
    micro_ros_agent_node = Node(
        package='micro_ros_agent',
        executable='micro_ros_agent',
        name='micro_ros_agent',
        output='screen',
        arguments=[
            'serial',
            '--dev', LaunchConfiguration('base_serial_port'),
            '-b', LaunchConfiguration('micro_ros_baudrate'),
            '-v', LaunchConfiguration('micro_ros_verbosity'),
        ],
        condition=IfCondition(LaunchConfiguration('micro_ros')),
    )

    description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(description_launch_path),
        launch_arguments={
            'use_sim_time': str(use_sim_time),
            'publish_joints': 'false',
            'urdf': LaunchConfiguration('urdf'),
        }.items()
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},
            ekf_config_path,
        ],
        remappings=[('odometry/filtered', LaunchConfiguration('odom_topic'))],
    )

    lidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_launch_dir, 'lidar.launch.py')),
        launch_arguments={
            'serial_port': LaunchConfiguration('lidar_serial_port'),
            'yaw': LaunchConfiguration('lidar_yaw'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('lidar')),
    )

    # Normally runs on the development computer (laptop.launch.py). Only use
    # status_monitor:=true when the Pi has a desktop/display.
    status_monitor_node = Node(
        package='p3dx_utils',
        executable='p3dx_status_monitor',
        name='p3dx_status_monitor',
        output='screen',
        condition=IfCondition(LaunchConfiguration('status_monitor')),
    )

    return [
        micro_ros_agent_node,
        description_launch,
        ekf_node,
        lidar_launch,
        status_monitor_node,
    ]


def generate_launch_description():
    urdf_path = PathJoinSubstitution(
        [FindPackageShare('p3dx_description'), 'urdf', 'p3dx.urdf.xacro']
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            name='micro_ros',
            default_value='true',
            description='Start the micro-ROS agent (serial)',
            choices=['true', 'false']
        ),

        DeclareLaunchArgument(
            name='base_serial_port',
            default_value='/dev/ttyACM0',
            description='Serial port of the micro-ROS board'
        ),

        DeclareLaunchArgument(
            name='micro_ros_baudrate',
            default_value='115200',
            description='micro-ROS baudrate'
        ),

        DeclareLaunchArgument(
            name='micro_ros_verbosity',
            default_value='4',
            description='micro-ROS agent verbosity (0-6)'
        ),

        DeclareLaunchArgument(
            name='urdf',
            default_value=urdf_path,
            description='Absolute path to robot urdf file'
        ),

        DeclareLaunchArgument(
            name='odom_topic',
            default_value='/odom',
            description='EKF out odometry topic'
        ),

        DeclareLaunchArgument(
            name='use_imu',
            default_value='false',
            description='Fuse /imu/data (MPU6050 gyro) in the EKF',
            choices=['true', 'false']
        ),

        DeclareLaunchArgument(
            name='lidar',
            default_value='true',
            description='Start the RPLidar A1 driver',
            choices=['true', 'false']
        ),

        DeclareLaunchArgument(
            name='lidar_serial_port',
            default_value='/dev/rplidar',
            description='RPLidar serial port'
        ),

        DeclareLaunchArgument(
            name='lidar_yaw',
            default_value='90',
            description='Rotation of the lidar scan around z in degrees'
        ),

        DeclareLaunchArgument(
            name='status_monitor',
            default_value='false',
            description='Start the status monitor GUI here (normally on the laptop)',
            choices=['true', 'false']
        ),

        OpaqueFunction(function=launch_setup)
    ])


# sources:
# https://navigation.ros.org/setup_guides/index.html#
# https://answers.ros.org/question/374976/ros2-launch-gazebolaunchpy-from-my-own-launch-file/
# https://github.com/ros2/rclcpp/issues/940
