"""Voice command node (Vosk speech in, Piper speech out, camera descriptions).

Runs inside the voice virtual environment, because vosk and piper-tts are installed there and a
normal ROS entry point would use the system Python and not find them. The module is started
with `python -m mockbotq_bringup.voice_command_node`; the venv was created with
--system-site-packages, so rclpy and this workspace (via PYTHONPATH) are still visible.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bringup = FindPackageShare('mockbotq_bringup')
    args = [
        DeclareLaunchArgument('voice_python',
                              default_value=os.path.expanduser('~/voice_env/bin/python3')),
        DeclareLaunchArgument(
            'voice_params',
            default_value=PathJoinSubstitution([bringup, 'config', 'voice.yaml'])),
        # false = no microphone; type commands on /voice/text
        DeclareLaunchArgument('audio_input', default_value='true'),
        DeclareLaunchArgument('detections_topic', default_value='/oak/nn/spatial_detections'),
        # Point this at your twist_mux input (e.g. cmd_vel_voice) if you use one.
        DeclareLaunchArgument('cmd_vel_topic', default_value='cmd_vel'),
    ]
    voice = ExecuteProcess(
        name='voice_command',
        cmd=[LaunchConfiguration('voice_python'), '-u', '-m',
             'mockbotq_bringup.voice_command_node',
             '--ros-args',
             '--params-file', LaunchConfiguration('voice_params'),
             '-p', ['audio_input:=', LaunchConfiguration('audio_input')],
             '-p', ['detections_topic:=', LaunchConfiguration('detections_topic')],
             '-r', ['cmd_vel:=', LaunchConfiguration('cmd_vel_topic')]],
        output='screen',
        respawn=True, respawn_delay=3.0)       # the robot is stopped if the node dies
    return LaunchDescription(args + [voice])
