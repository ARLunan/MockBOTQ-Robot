"""OAK-D Lite with spatial (3D) neural-network detection.

Wraps depthai_ros_driver/driver.launch.py and feeds it config/oak_driver.yaml, which turns the
network on (pipeline_gen.i_nn_type: spatial, rgb.i_enable_nn: true).
Detections: /<camera_name>/nn/spatial_detections  (vision_msgs/Detection3DArray)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bringup = FindPackageShare('mockbotq_bringup')
    args = [
        DeclareLaunchArgument('camera_name', default_value='oak'),
        # The driver's own default is OAK-D-PRO. If OAK-D-LITE is rejected, try OAK-D-Lite.
        DeclareLaunchArgument('camera_model', default_value='OAK-D-LITE'),
        # Frame the camera is mounted on, and its pose in that frame (meters / radians).
        # Set these to where the camera really sits. Don't also add a fixed joint for the
        # camera in the URDF, or the TF tree gets two parents for the same frame.
        DeclareLaunchArgument('parent_frame', default_value='base_link'),
        DeclareLaunchArgument('cam_pos_x', default_value='0.10'),
        DeclareLaunchArgument('cam_pos_y', default_value='0.0'),
        DeclareLaunchArgument('cam_pos_z', default_value='0.20'),
        DeclareLaunchArgument('cam_roll', default_value='0.0'),
        DeclareLaunchArgument('cam_pitch', default_value='0.0'),
        DeclareLaunchArgument('cam_yaw', default_value='0.0'),
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution([bringup, 'config', 'oak_driver.yaml'])),
        DeclareLaunchArgument('use_rviz', default_value='false'),
    ]
    names = ['camera_model', 'parent_frame', 'cam_pos_x', 'cam_pos_y', 'cam_pos_z',
             'cam_roll', 'cam_pitch', 'cam_yaw', 'params_file', 'use_rviz']
    forwarded = {n: LaunchConfiguration(n) for n in names}
    forwarded['name'] = LaunchConfiguration('camera_name')

    driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('depthai_ros_driver'), 'launch', 'driver.launch.py'])),
        launch_arguments=forwarded.items())
    return LaunchDescription(args + [driver])
