"""Bring up the whole MockBOTQ base.

    ros2 launch mockbotq_bringup base.launch.py
    ros2 launch mockbotq_bringup base.launch.py use_camera:=false use_lidar:=false

arduino_proxy starts first; everything else starts `delay` seconds later. An optional part whose
package is not installed is skipped with a message instead of stopping the launch.
"""
import os
import tempfile

from ament_index_python.packages import (PackageNotFoundError, get_package_share_directory)
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable,
                            TimerAction)
from launch.event_handlers import OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap

from mockbotq_bringup import config

SWITCHES = {
    'use_proxy': 'arduino_proxy (bridge to the MCU)',
    'use_ekf': 'robot_localization EKF, publishes odom -> base_link',
    'use_joy': 'joy + teleop_twist_joy (Logitech F710)',
    'use_lidar': 'LD19 lidar on /scan',
    'use_camera': 'OAK-D with spatial detections',
    'use_battery_control': 'ros2_control + battery_state_broadcaster for the INA237',
}


def installed(package):
    try:
        get_package_share_directory(package)
        return True
    except PackageNotFoundError:
        return False


def build(context):
    share = get_package_share_directory('mockbotq_bringup')

    def cfg(name):
        return os.path.join(share, 'config', name)

    def on(switch):
        return LaunchConfiguration(switch).perform(context).lower() in ('true', '1', 'yes')

    def optional(switch, packages):
        if not on(switch):
            return False
        missing = [p for p in packages if not installed(p)]
        for p in missing:
            actions.append(LogInfo(msg=f'[base.launch] {switch}: package {p} not found, skipping'))
        return not missing

    header = config.find()
    hw = config.parse(header)
    actions_env = [SetEnvironmentVariable('MOCKBOTQ_CONFIG', header)]

    actions = actions_env
    nodes = []

    def ours(executable):
        return Node(package='mockbotq_bringup', executable=executable, output='screen',
                    respawn=True, respawn_delay=2.0)

    nodes += [ours('base_controller'), ours('imu_node'), ours('ultrasonic_node'),
              ours('power_node')]
    nodes.append(Node(package='twist_mux', executable='twist_mux', output='screen',
                      parameters=[cfg('twist_mux.yaml')], respawn=True, respawn_delay=2.0,
                      remappings=[('cmd_vel_out', '/cmd_vel')]))

    for sensor in ('IMU', 'LIDAR', 'US'):
        child = hw[f'{sensor}_FRAME']
        args = []
        for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw'):
            args += [f'--{k}', str(hw[f'{sensor}_{k.upper()}'])]
        nodes.append(Node(package='tf2_ros', executable='static_transform_publisher',
                          name=f'tf_{child}',
                          arguments=args + ['--frame-id', hw['BASE_FRAME'],
                                            '--child-frame-id', child]))

    if optional('use_ekf', ['robot_localization']):
        nodes.append(Node(package='robot_localization', executable='ekf_node',
                          name='ekf_filter_node', output='screen', parameters=[cfg('ekf.yaml')],
                          respawn=True, respawn_delay=2.0))

    if optional('use_joy', ['joy', 'teleop_twist_joy']):
        nodes.append(Node(package='joy', executable='joy_node', name='joy_node', output='screen',
                          parameters=[cfg('teleop_f710.yaml')], respawn=True, respawn_delay=2.0))
        nodes.append(Node(package='teleop_twist_joy', executable='teleop_node',
                          name='teleop_twist_joy_node', output='screen',
                          parameters=[cfg('teleop_f710.yaml')], respawn=True, respawn_delay=2.0,
                          remappings=[('cmd_vel', '/joy_vel')]))

    if optional('use_lidar', ['ldlidar_stl_ros2']):
        nodes.append(Node(package='ldlidar_stl_ros2', executable='ldlidar_stl_ros2_node',
                          name='LD19', output='screen', parameters=[{
                              'product_name': 'LDLiDAR_LD19', 'topic_name': hw['LIDAR_TOPIC'],
                              'frame_id': hw['LIDAR_FRAME'], 'port_name': hw['LIDAR_PORT'],
                              'port_baudrate': hw['LIDAR_BAUD'],
                              'laser_scan_dir': hw['LIDAR_SCAN_CCW'],
                              'enable_angle_crop_func': False,
                              'angle_crop_min': 135.0, 'angle_crop_max': 225.0}],
                          respawn=True, respawn_delay=5.0))

    if optional('use_camera', ['depthai_ros_driver']):
        launch_dir = os.path.join(get_package_share_directory('depthai_ros_driver'), 'launch')
        # v3 drivers ship driver.launch.py, v2 drivers ship camera.launch.py
        name = next((n for n in ('driver.launch.py', 'camera.launch.py')
                     if os.path.exists(os.path.join(launch_dir, n))), None)
        if name:
            nodes.append(GroupAction([
                SetRemap(src='/oak/rgb/image_raw', dst='/oak/image_raw'),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(launch_dir, name)),
                    launch_arguments={'name': 'oak', 'params_file': cfg('oak.yaml')}.items()),
            ]))
        else:
            actions.append(LogInfo(msg='[base.launch] use_camera: no known depthai launch file'))

    if optional('use_battery_control', ['mockbotq_hardware', 'controller_manager',
                                        'battery_state_broadcaster', 'robot_state_publisher']):
        nodes.extend(battery_control(hw))

    if on('use_proxy'):
        if not installed('arduino_router_ros'):
            raise RuntimeError('package arduino_router_ros not found: run ./run.sh once, or build '
                               'and source it. For a test without the MCU use use_proxy:=false')
        proxy = Node(package='arduino_router_ros', executable='arduino_proxy', output='screen',
                     respawn=True, respawn_delay=2.0)
        started = []

        def after_proxy(event, ctx):
            if started:          # the proxy respawned; the other nodes are already running
                return []
            started.append(True)
            return [TimerAction(period=float(LaunchConfiguration('delay').perform(ctx)),
                                actions=nodes)]

        actions += [RegisterEventHandler(OnProcessStart(target_action=proxy, on_start=after_proxy)),
                    proxy]
    else:
        actions += nodes
    return actions


def battery_control(hw):
    share = get_package_share_directory('mockbotq_hardware')

    def filled(name):
        """The template with its @NAME@ placeholders taken from mockbotq_config.h."""
        with open(os.path.join(share, 'config', name)) as f:
            text = f.read()
        for key in ('BATTERY_MIN_V', 'BATTERY_MAX_V', 'BATTERY_TIMEOUT_S'):
            text = text.replace(f'@{key}@', str(float(hw[key])))
        return text

    urdf = filled('battery.urdf')
    with tempfile.NamedTemporaryFile('w', prefix='mockbotq_controllers_', suffix='.yaml',
                                     delete=False) as f:
        f.write(filled('controllers.yaml'))
        controllers = f.name
    topic = '/mockbotq/battery_description'
    description = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        name='battery_description_publisher', output='screen',
        parameters=[{'robot_description': urdf}],
        remappings=[('robot_description', topic), ('joint_states', '/mockbotq/battery_joints')],
        respawn=True, respawn_delay=2.0)
    manager = Node(
        package='controller_manager', executable='ros2_control_node', output='screen',
        parameters=[controllers], remappings=[('robot_description', topic)],
        respawn=True, respawn_delay=2.0)

    def spawn(event, ctx):       # also runs again if the controller manager respawns
        return [Node(package='controller_manager', executable='spawner', output='screen',
                     arguments=['battery_state_broadcaster', '--param-file', controllers,
                                '--controller-manager-timeout', '30'])]

    return [description,
            RegisterEventHandler(OnProcessStart(target_action=manager, on_start=spawn)),
            manager]


def generate_launch_description():
    args = [DeclareLaunchArgument(k, default_value='true', description=v)
            for k, v in SWITCHES.items()]
    args.append(DeclareLaunchArgument(
        'delay', default_value='2.0',
        description='seconds between starting arduino_proxy and starting the other nodes'))
    return LaunchDescription(args + [OpaqueFunction(function=build)])
