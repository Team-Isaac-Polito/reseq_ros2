"""MK2 simulation with the dexterity world. Our manager is the only arm commander."""

import os
import signal
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from launch import LaunchDescription

TEAM_ARM_CONTROLLER = 'cartesian_arm_controller'


def stop_team_arm_controller(event, context):
    """Stop the team's Cartesian controller as soon as it starts.

    In velocity mode it publishes a zero command 12.5 times a second, which would fight
    our joint velocity commands. The team's package is not edited; we remove the node here.
    """
    if TEAM_ARM_CONTROLLER in event.process_name:
        os.kill(event.pid, signal.SIGTERM)


def setup(context):
    core = Path(get_package_share_directory('reseq_ros2'))
    sim = Path(get_package_share_directory('reseq_sim'))
    gz_sim = Path(get_package_share_directory('ros_gz_sim'))
    package = Path(get_package_share_directory('reseq_arm_autonomy'))
    use_sim = {'use_sim_time': True}
    world = LaunchConfiguration('world').perform(context)
    world_path = Path(world)
    if not world_path.is_absolute():
        world_path = package / 'worlds' / world
    if not world_path.exists():
        world_path = sim / 'worlds' / world
    resources = [
        str(Path(get_package_share_directory('reseq_arm_mk2')).parent),
        str(Path(get_package_share_directory('reseq_description')).parent),
        os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
    ]
    actions = [
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', ':'.join(resources)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(core / 'launch/reseq_launch.py')),
            launch_arguments={
                'version': 'mk2',
                'config_file': 'reseq_mk2_vcan.yaml',
                'arm': 'true',
                'use_sim_time': 'true',
                'sim_mode': 'true',
                'sensors': 'false',
                'slam': 'false',
                'autonomy': 'false',
                'app': 'false',
                'launch_yaw_controllers': 'true',
                'launch_pitch_controllers': 'true',
                'passive_yaw': 'false',
            }.items(),
        ),
    ]
    if LaunchConfiguration('keep_team_arm_controller').perform(context) != 'true':
        actions.append(RegisterEventHandler(OnProcessStart(on_start=stop_team_arm_controller)))
    gz_sensors = '/opt/ros/jazzy/opt/gz_sensors_vendor/lib'
    sensor_paths = [gz_sensors, os.environ.get('GZ_SENSORS_PLUGIN_PATH', '')]
    server_flags = '-r -s -v2'
    if LaunchConfiguration('headless_rendering').perform(context) == 'true':
        # Render the camera with EGL and no display (GPU node without X).
        server_flags += ' --headless-rendering'
    actions += [
        SetEnvironmentVariable('GZ_SENSORS_PLUGIN_PATH', ':'.join(sensor_paths)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gz_sim / 'launch/gz_sim.launch.py')),
            launch_arguments={
                'gz_args': f'{server_flags} {world_path}',
                'on_exit_shutdown': 'true',
            }.items(),
        ),
        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-name', 'reseq',
                '-topic', '/robot_description',
                '-x', LaunchConfiguration('spawn_x'),
                '-y', LaunchConfiguration('spawn_y'),
                '-z', '0.2',
                '-Y', LaunchConfiguration('spawn_yaw'),
            ],
            output='screen',
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            parameters=[{'config_file': str(sim / 'config/gz_bridge.yaml')}],
        ),
    ]
    if LaunchConfiguration('gui').perform(context) == 'true':
        actions.append(ExecuteProcess(cmd=['gz', 'sim', '-g', '-v2'], output='log'))
    api_port = int(LaunchConfiguration('api_port').perform(context))
    if LaunchConfiguration('manager').perform(context) == 'true':
        actions.append(
            Node(
                package='reseq_arm_autonomy',
                executable='arm_manager',
                name='arm_manager',
                prefix=LaunchConfiguration('manager_python'),
                output='screen',
                parameters=[use_sim, {'api_port': api_port}],
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument('world', default_value='dexterity.world'),
            DeclareLaunchArgument('gui', default_value='true'),
            DeclareLaunchArgument('headless_rendering', default_value='false'),
            DeclareLaunchArgument('spawn_x', default_value='0.0'),
            DeclareLaunchArgument('spawn_y', default_value='0.0'),
            DeclareLaunchArgument('spawn_yaw', default_value='0.0'),
            DeclareLaunchArgument('api_port', default_value='8766'),
            DeclareLaunchArgument('manager', default_value='true'),
            DeclareLaunchArgument('manager_python', default_value='/usr/bin/python3'),
            DeclareLaunchArgument('keep_team_arm_controller', default_value='false'),
            OpaqueFunction(function=setup),
        ]
    )
