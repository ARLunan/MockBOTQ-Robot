"""The whole MockBOTQ robot: the base plus everything that sits on top of it.

    ros2 launch mockbotq_bringup robot.launch.py
    ros2 launch mockbotq_bringup robot.launch.py use_camera:=false use_lidar:=false

Includes base.launch.py (arduino_proxy, the MCU nodes, battery monitor) and adds:
    twist_mux      key_vel / joy_vel / nav_vel / safety_vel  ->  /cmd_vel
    EKF            /odom/unfiltered + /imu/data              ->  /odometry/filtered, odom -> base_link
    teleop         joy + teleop_twist_joy (Logitech F710)    ->  /joy_vel
    LD19 lidar     /scan
    OAK-D camera   your camera.launch.py, optionally with the detection overlay

teleop_twist_joy, the LD19 driver and depthai_ros_driver come from your own workspace and must be
built and sourced first. A missing optional package is skipped with a message.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from mockbotq_bringup import config
from mockbotq_bringup.launch_util import switch_on, wanted

# switch: (default, description)
SWITCHES = {
    'use_base': ('true', 'include base.launch.py (the MCU side); false = only the nodes below'),
    'use_twist_mux': ('true', 'twist_mux, the only publisher of /cmd_vel'),
    'use_ekf': ('true', 'robot_localization EKF, publishes odom -> base_link'),
    'use_joy': ('true', 'joy + teleop_twist_joy (Logitech F710)'),
    'use_lidar': ('true', 'LD19 lidar on /scan'),
    'use_camera': ('true', 'OAK-D with spatial detections'),
    'use_overlay': ('false', 'camera image with detection boxes on /debug/detections_image'),
}
# passed on to base.launch.py
BASE_ARGS = {
    'use_proxy': ('true', 'arduino_proxy (bridge to the MCU)'),
    'use_battery_control': ('true', 'ros2_control + battery_state_broadcaster for the INA237'),
    'delay': ('2.0', 'seconds between starting arduino_proxy and the MCU nodes'),
}


def build(context):
    share = get_package_share_directory('mockbotq_bringup')

    def cfg(name):
        return os.path.join(share, 'config', name)

    hw = config.parse(config.find())
    actions = []

    if switch_on(context, 'use_base'):
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'base.launch.py')),
            launch_arguments={k: LaunchConfiguration(k).perform(context)
                              for k in BASE_ARGS}.items()))

    def ours(executable):
        return Node(package='mockbotq_bringup', executable=executable, output='screen',
                    respawn=True, respawn_delay=2.0)

    if wanted(context, 'use_twist_mux', ['twist_mux'], actions, 'robot.launch'):
        actions.append(Node(package='twist_mux', executable='twist_mux', output='screen',
                            parameters=[cfg('twist_mux.yaml')], respawn=True, respawn_delay=2.0,
                            remappings=[('cmd_vel_out', '/cmd_vel')]))

    if wanted(context, 'use_ekf', ['robot_localization'], actions, 'robot.launch'):
        actions.append(Node(package='robot_localization', executable='ekf_node',
                            name='ekf_filter_node', output='screen',
                            parameters=[cfg('ekf.yaml')], respawn=True, respawn_delay=2.0))

    if wanted(context, 'use_joy', ['joy', 'teleop_twist_joy'], actions, 'robot.launch'):
        launch_dir = os.path.join(get_package_share_directory('teleop_twist_joy'), 'launch')
        actions.append(GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'teleop-launch.py')),
            launch_arguments={'joy_vel': '/joy_vel',           # through twist_mux, not /cmd_vel
                              'config_filepath': cfg('f710.yaml'),
                              'publish_stamped_twist': 'false'}.items())]))

    if wanted(context, 'use_lidar', ['ldlidar_stl_ros2'], actions, 'robot.launch'):
        child = hw['LIDAR_FRAME']
        args = []
        for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw'):
            args += [f'--{k}', str(hw[f'LIDAR_{k.upper()}'])]
        actions.append(Node(package='tf2_ros', executable='static_transform_publisher',
                            name=f'tf_{child}',
                            arguments=args + ['--frame-id', hw['BASE_FRAME'],
                                              '--child-frame-id', child]))
        actions.append(Node(package='ldlidar_stl_ros2', executable='ldlidar_stl_ros2_node',
                            name='LD19', output='screen', parameters=[{
                                'product_name': 'LDLiDAR_LD19', 'topic_name': hw['LIDAR_TOPIC'],
                                'frame_id': child, 'port_name': hw['LIDAR_PORT'],
                                'port_baudrate': hw['LIDAR_BAUD'],
                                'laser_scan_dir': hw['LIDAR_SCAN_CCW'],
                                'enable_angle_crop_func': False,
                                'angle_crop_min': 135.0, 'angle_crop_max': 225.0}],
                            respawn=True, respawn_delay=5.0))

    if wanted(context, 'use_camera', ['depthai_ros_driver'], actions, 'robot.launch'):
        actions.append(GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'camera.launch.py')))]))
        if switch_on(context, 'use_overlay'):
            actions.append(ours('detection_overlay'))
    return actions


def generate_launch_description():
    args = [DeclareLaunchArgument(k, default_value=d, description=t)
            for k, (d, t) in {**SWITCHES, **BASE_ARGS}.items()]
    return LaunchDescription(args + [OpaqueFunction(function=build)])
