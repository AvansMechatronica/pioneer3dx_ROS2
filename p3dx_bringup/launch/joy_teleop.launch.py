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

# Joystick teleop on the laptop: joy_linux + teleop_twist_joy.
#
# Arguments:
#   connection:=usb        Esperanza USB gamepad (default)
#   connection:=bluetooth  PS4 controller via Bluetooth
#   left_handed:=true      drive with the right stick, enable with L1
#   dev:=/dev/input/jsN    override the joystick device
#                          (default: USB by-id path, or the PS4 found by name)
#
# Usage:
#   ros2 launch p3dx_bringup joy_teleop.launch.py
#   ros2 launch p3dx_bringup joy_teleop.launch.py connection:=bluetooth
#   ros2 launch p3dx_bringup joy_teleop.launch.py connection:=bluetooth dev:=/dev/input/js1

import glob
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

USB_DEV = '/dev/input/by-id/usb-0810_USB_Gamepad-joystick'
PS4_NAME = 'Wireless Controller'  # kernel name of a DualShock 4 via Bluetooth


def find_js_by_name(name):
    """Return /dev/input/jsN of the first joystick whose name contains `name`."""
    for js in sorted(glob.glob('/sys/class/input/js*')):
        try:
            with open(os.path.join(js, 'device', 'name')) as f:
                if name in f.read():
                    return '/dev/input/' + os.path.basename(js)
        except OSError:
            pass
    return None


def launch_setup(context, *args, **kwargs):
    connection = LaunchConfiguration('connection').perform(context)
    left_handed = LaunchConfiguration('left_handed').perform(context) == 'true'
    dev = LaunchConfiguration('dev').perform(context)
    warning = []
    if not dev:
        if connection == 'usb':
            dev = USB_DEV
        else:
            dev = find_js_by_name(PS4_NAME)
            if dev is None:
                dev = '/dev/input/js0'
                warning = [LogInfo(msg=f'No "{PS4_NAME}" joystick found: is the PS4 '
                                       f'controller paired and connected? Falling back to {dev}')]

    hand = 'left' if left_handed else 'right'
    joy_config_path = os.path.join(
        get_package_share_directory('p3dx_bringup'), 'config',
        f'joy_{connection}_{hand}_handed.yaml')

    return warning + [
        LogInfo(msg=f'Joystick: {connection}, {hand}-handed, device {dev}'),

        Node(
            package='joy_linux',
            executable='joy_linux_node',
            name='joy_linux_node',
            output='screen',
            parameters=[{'dev': dev}],
        ),

        Node(
            package='teleop_twist_joy',
            executable='teleop_node',
            name='teleop_twist_joy_node',
            output='screen',
            parameters=[joy_config_path],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'connection',
            default_value='usb',
            description='Joystick connection: usb (Esperanza gamepad) or bluetooth (PS4 controller)',
            choices=['usb', 'bluetooth'],
        ),
        DeclareLaunchArgument(
            'left_handed',
            default_value='false',
            description='Use left-handed joystick configuration (default: false for right-handed)',
            choices=['true', 'false'],
        ),
        DeclareLaunchArgument(
            'dev',
            default_value='',
            description='Joystick device (empty = default for the chosen connection)',
        ),
        OpaqueFunction(function=launch_setup),
    ])
