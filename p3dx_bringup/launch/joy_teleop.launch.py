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
#   speed_scale:=0.5       scale the speeds in the config file, 0.0 - 1.0
#                          (default: 1.0 = full speed)
#
# Usage:
#   ros2 launch p3dx_bringup joy_teleop.launch.py
#   ros2 launch p3dx_bringup joy_teleop.launch.py connection:=bluetooth
#   ros2 launch p3dx_bringup joy_teleop.launch.py connection:=bluetooth dev:=/dev/input/js1
#   ros2 launch p3dx_bringup joy_teleop.launch.py speed_scale:=0.3

import glob
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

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


def parse_speed_scale(text):
    """Return `text` as a float, or raise if it is not between 0.0 and 1.0."""
    try:
        scale = float(text)
    except ValueError:
        scale = -1.0
    if not 0.0 <= scale <= 1.0:
        raise RuntimeError(f'speed_scale must be between 0.0 and 1.0, got "{text}"')
    return scale


def load_scaled_config(path, speed_scale):
    """Load the teleop parameters and multiply the speed scales by `speed_scale`."""
    with open(path) as f:
        params = yaml.safe_load(f)['teleop_twist_joy_node']['ros__parameters']
    for group in ('scale_linear', 'scale_angular'):
        params[group] = {axis: float(value) * speed_scale
                         for axis, value in params[group].items()}
    return params


def launch_setup(context, *args, **kwargs):
    connection = LaunchConfiguration('connection').perform(context)
    left_handed = LaunchConfiguration('left_handed').perform(context) == 'true'
    dev = LaunchConfiguration('dev').perform(context)
    speed_scale = parse_speed_scale(LaunchConfiguration('speed_scale').perform(context))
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
    joy_params = load_scaled_config(joy_config_path, speed_scale)

    return warning + [
        LogInfo(msg=f'Joystick: {connection}, {hand}-handed, device {dev}, '
                    f'speed scale {speed_scale}'),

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
            parameters=[joy_params],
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
        DeclareLaunchArgument(
            'speed_scale',
            default_value='1.0',
            description='Speed scale between 0.0 (standstill) and 1.0 (full speed)',
        ),
        OpaqueFunction(function=launch_setup),
    ])
