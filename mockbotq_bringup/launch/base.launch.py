"""MockBOTQ base: everything that talks to the STM32 MCU, and nothing else.

    ros2 launch mockbotq_bringup base.launch.py

The MCU sketch drives the motors and reads the encoders, IMU, ultrasonic sensor and INA237. This
launch file starts arduino_proxy (the bridge to it) and the Python nodes that turn its telemetry
into ROS topics:

    in : /cmd_vel                     (Twist)
    out: /odom/unfiltered, /imu/data_raw, /imu/data, /range/ultrasonic, /current, /voltage,
         /battery_state_broadcaster/battery_state, /safety_vel, /joint_states, TF for the IMU
         and ultrasonic frames

EKF, joystick, twist_mux, lidar and camera are NOT started here: use robot.launch.py.

Run alone, /cmd_vel is not behind twist_mux, so /safety_vel (overcurrent / stalled wheel) has no
effect on it. The MCU still stops the motors itself; twist_mux only mirrors that in ROS.
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler,
                            SetEnvironmentVariable, TimerAction)
from launch.event_handlers import OnProcessStart
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from mockbotq_bringup import config
from mockbotq_bringup.launch_util import installed, wanted

SWITCHES = {
    'use_proxy': 'arduino_proxy (bridge to the MCU)',
    'use_battery_control': 'ros2_control + battery_state_broadcaster for the INA237',
}


def build(context):
    header = config.find()
    hw = config.parse(header)
    actions = [SetEnvironmentVariable('MOCKBOTQ_CONFIG', header)]
    nodes = []

    def ours(executable):
        return Node(package='mockbotq_bringup', executable=executable, output='screen',
                    respawn=True, respawn_delay=2.0)

    nodes += [ours('base_controller'), ours('imu_node'), ours('ultrasonic_node'),
              ours('power_node')]

    for sensor in ('IMU', 'US'):                       # the sensors wired to the MCU
        child = hw[f'{sensor}_FRAME']
        args = []
        for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw'):
            args += [f'--{k}', str(hw[f'{sensor}_{k.upper()}'])]
        nodes.append(Node(package='tf2_ros', executable='static_transform_publisher',
                          name=f'tf_{child}',
                          arguments=args + ['--frame-id', hw['BASE_FRAME'],
                                            '--child-frame-id', child]))

    if wanted(context, 'use_battery_control',
              ['mockbotq_hardware', 'controller_manager', 'battery_state_broadcaster',
               'robot_state_publisher'], actions, 'base.launch'):
        nodes.extend(battery_control(hw))

    if LaunchConfiguration('use_proxy').perform(context).lower() in ('true', '1', 'yes'):
        if not installed('arduino_router_ros'):
            raise RuntimeError('package arduino_router_ros not found: build it in ~/ros2_ws and '
                               'source that workspace. For a test without the MCU use '
                               'use_proxy:=false')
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
