# Development computer (laptop) launch for the Pioneer P3-DX (see system overview).
#
# Runs on the laptop, next to robot.launch.py on the Raspberry Pi. Both use
# ROS_DOMAIN_ID=0 and reach each other over the p3dx1 hotspot or ethernet.
#
# Starts:
#   - p3dx_status_monitor   GUI: robot status, reset            (status_monitor:=true)
#   - teleop                joy_linux + teleop_twist_joy         (joy:=true joy_connection:=usb|bluetooth)
#   - mode:=none            RViz with the robot model            (rviz:=true)
#   - mode:=slam            slam_toolbox (map building) + RViz
#   - mode:=navigation      Nav2 on an existing map + RViz       (map:=/path/map.yaml)
#
# Usage:
#   ros2 launch p3dx_bringup laptop.launch.py
#   ros2 launch p3dx_bringup laptop.launch.py mode:=slam joy:=true
#   ros2 launch p3dx_bringup laptop.launch.py mode:=navigation map:=$HOME/maps/lokaal.yaml

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    mode = LaunchConfiguration('mode').perform(context)
    rviz = LaunchConfiguration('rviz').perform(context)
    map_path = LaunchConfiguration('map').perform(context)

    actions = [
        Node(
            package='p3dx_utils',
            executable='p3dx_status_monitor',
            name='p3dx_status_monitor',
            output='screen',
            condition=IfCondition(LaunchConfiguration('status_monitor')),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('p3dx_bringup'), 'launch', 'joy_teleop.launch.py')),
            launch_arguments={
                'left_handed': LaunchConfiguration('left_handed'),
                'connection': LaunchConfiguration('joy_connection'),
                'dev': LaunchConfiguration('joy_dev'),
            }.items(),
            condition=IfCondition(LaunchConfiguration('joy')),
        ),
    ]

    if mode == 'none':
        if rviz == 'true':
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(
                    get_package_share_directory('p3dx_viz'), 'launch', 'robot_model.launch.py'))
            ))
    else:
        nav_args = {'sim': 'false', 'rviz': rviz}
        if mode == 'navigation' and map_path:
            nav_args['map'] = map_path
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('p3dx_navigation'), 'launch', f'{mode}.launch.py')),
            launch_arguments=nav_args.items(),
        ))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            name='status_monitor',
            default_value='true',
            description='Start the status monitor GUI',
            choices=['true', 'false']
        ),

        DeclareLaunchArgument(
            name='mode',
            default_value='none',
            description='none: only RViz robot model, slam: build a map, navigation: Nav2',
            choices=['none', 'slam', 'navigation']
        ),

        DeclareLaunchArgument(
            name='rviz',
            default_value='true',
            description='Start RViz',
            choices=['true', 'false']
        ),

        DeclareLaunchArgument(
            name='map',
            default_value='',
            description='Map yaml for mode:=navigation (empty = default map of p3dx_navigation)'
        ),

        DeclareLaunchArgument(
            name='joy',
            default_value='false',
            description='Start joystick teleop (joy_linux + teleop_twist_joy)',
            choices=['true', 'false']
        ),

        DeclareLaunchArgument(
            name='left_handed',
            default_value='false',
            description='Left-handed joystick configuration',
            choices=['true', 'false']
        ),

        DeclareLaunchArgument(
            name='joy_connection',
            default_value='usb',
            description='Joystick connection: usb (Esperanza gamepad) or bluetooth (PS4 controller)',
            choices=['usb', 'bluetooth']
        ),

        DeclareLaunchArgument(
            name='joy_dev',
            default_value='',
            description='Joystick device (empty = default for joy_connection)'
        ),

        OpaqueFunction(function=launch_setup)
    ])
