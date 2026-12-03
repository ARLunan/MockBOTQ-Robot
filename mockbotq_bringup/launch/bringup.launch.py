"""Everything: description (TF), base/motors, lidar, IMU, ultrasonics, EKF, camera, voice.

Each part can be switched off, e.g.:
  ros2 launch mockbotq_bringup bringup.launch.py use_voice:=false use_lidar:=false
  ros2 launch mockbotq_bringup bringup.launch.py audio_input:=false      # voice by typing

!! The package/file names marked ASSUMED below are guesses. Rename them to match your robot.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

SWITCHES = ['use_description', 'use_base', 'use_lidar', 'use_imu', 'use_ultrasonics',
            'use_ekf', 'use_camera', 'use_voice']


def include(package, launch_file, switch, extra=None):
    args = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    args.update(extra or {})
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare(package), 'launch', launch_file])),
        launch_arguments=args.items(),
        condition=IfCondition(LaunchConfiguration(switch)))


def generate_launch_description():
    bringup = FindPackageShare('mockbotq_bringup')
    declared = [DeclareLaunchArgument('use_sim_time', default_value='false')]
    declared += [DeclareLaunchArgument(s, default_value='true') for s in SWITCHES]
    declared += [
        DeclareLaunchArgument('audio_input', default_value='true'),
        DeclareLaunchArgument('voice_cmd_vel_topic', default_value='cmd_vel'),
        DeclareLaunchArgument(
            'ekf_params', default_value=PathJoinSubstitution([bringup, 'config', 'ekf.yaml'])),
    ]

    description = include('mockbotq_description', 'description.launch.py',       # ASSUMED
                          'use_description')
    base = include('mockbotq_bringup', 'base.launch.py', 'use_base')               # ASSUMED
    lidar = include('mockbotq_bringup', 'lidar.launch.py', 'use_lidar')            # ASSUMED
    imu = include('mockbotq_bringup', 'imu.launch.py', 'use_imu')                  # ASSUMED
    ultrasonics = include('mockbotq_bringup', 'ultrasonics.launch.py',             # ASSUMED
                          'use_ultrasonics')

    ekf = Node(
        package='robot_localization', executable='ekf_node', name='ekf_filter_node',
        output='screen',
        parameters=[LaunchConfiguration('ekf_params'),
                    {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                                    value_type=bool)}],
        condition=IfCondition(LaunchConfiguration('use_ekf')))

    camera = include('mockbotq_bringup', 'camera.launch.py', 'use_camera')
    voice = include('mockbotq_bringup', 'voice.launch.py', 'use_voice', {
        'audio_input': LaunchConfiguration('audio_input'),
        'cmd_vel_topic': LaunchConfiguration('voice_cmd_vel_topic')})

    return LaunchDescription(declared + [
        description, base, lidar, imu, ultrasonics, ekf,
        TimerAction(period=3.0, actions=[camera]),   # let TF and the base come up first
        TimerAction(period=8.0, actions=[voice]),    # camera must be publishing before voice
    ])
