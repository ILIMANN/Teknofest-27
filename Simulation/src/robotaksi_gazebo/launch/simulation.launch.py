#!/usr/bin/env python3
"""Launch the course, sensors, real CAN bridges, and simulated vehicle ECU."""

import os
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _delete_temporary_world(context, world_path):
    del context
    try:
        os.unlink(world_path)
    except FileNotFoundError:
        pass


def _launch_world(context, package_share, models_path):
    source_world = os.path.join(package_share, 'worlds', 'parkur.world')
    tree = ET.parse(source_world)
    world = tree.getroot().find('./world')

    # Ignore any embedded car copy if the world is later re-saved from Gazebo.
    # The current URDF is spawned separately below.
    for model in list(world.findall('model')):
        if model.get('name') == 'robotaksi':
            world.remove(model)

    descriptor, temporary_world = tempfile.mkstemp(
        prefix='robotaksi_sensor_only_', suffix='.world')
    os.close(descriptor)
    tree.write(temporary_world, encoding='utf-8', xml_declaration=True)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('gazebo_ros'),
                'launch',
                'gazebo.launch.py',
            )
        ),
        launch_arguments={
            'world': temporary_world,
            'gui': LaunchConfiguration('gui'),
            'extra_gazebo_args': f'--model-path {models_path}',
        }.items(),
    )
    cleanup = RegisterEventHandler(
        OnShutdown(
            on_shutdown=[
                OpaqueFunction(
                    function=_delete_temporary_world,
                    kwargs={'world_path': temporary_world},
                )
            ]
        )
    )
    return [gazebo, cleanup]


def generate_launch_description():
    package_share = get_package_share_directory('robotaksi_gazebo')
    smart_can_share = get_package_share_directory('smart_can_stuff')
    socketcan_share = get_package_share_directory('ros2_socketcan')
    models_path = os.path.join(package_share, 'models')
    xacro_path = os.path.join(package_share, 'urdf', 'robotaksi.urdf.xacro')
    robot_description = ParameterValue(
        Command(['xacro ', xacro_path]), value_type=str)

    existing_model_path = os.environ.get('GAZEBO_MODEL_PATH', '')
    gazebo_model_path = (
        f'{models_path}:{existing_model_path}'
        if existing_model_path else models_path
    )

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('can_interface', default_value='vcan0'),
        DeclareLaunchArgument('x', default_value='33.3216'),
        DeclareLaunchArgument('y', default_value='-22.1187'),
        DeclareLaunchArgument('Y', default_value='1.66263'),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', gazebo_model_path),
        OpaqueFunction(
            function=_launch_world,
            kwargs={
                'package_share': package_share,
                'models_path': models_path,
            },
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
            output='screen',
        ),
        TimerAction(
            period=3.0,
            actions=[
                Node(
                    package='gazebo_ros',
                    executable='spawn_entity.py',
                    arguments=[
                        '-entity', 'robotaksi',
                        '-topic', 'robot_description',
                        '-x', LaunchConfiguration('x'),
                        '-y', LaunchConfiguration('y'),
                        '-z', '0.1',
                        '-Y', LaunchConfiguration('Y'),
                    ],
                    output='screen',
                )
            ],
        ),
        Node(
            package='robotaksi_gazebo',
            executable='zed_remapper.py',
            output='screen',
        ),
        Node(
            package='robotaksi_gazebo',
            executable='sim_velodyne.py',
            parameters=[{'point_z': -0.40}],
            output='screen',
        ),
        Node(
            package='robotaksi_gazebo',
            executable='sim_ins.py',
            output='screen',
        ),
        Node(
            package='robotaksi_gazebo',
            executable='sim_xsens.py',
            output='screen',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                socketcan_share, 'launch', 'socket_can_receiver.launch.py')),
            launch_arguments={
                'interface': LaunchConfiguration('can_interface'),
                'interval_sec': '0.01',
                'enable_can_fd': 'false',
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                socketcan_share, 'launch', 'socket_can_sender.launch.py')),
            launch_arguments={
                'interface': LaunchConfiguration('can_interface'),
                'timeout_sec': '0.01',
                'enable_can_fd': 'false',
            }.items(),
        ),
        Node(
            package='smart_can_stuff',
            executable='can2ros_node',
            parameters=[{
                'dbw_dbc_file': os.path.join(
                    smart_can_share, 'launch', 'rc_unit.dbc'),
            }],
            output='screen',
        ),
        Node(
            package='smart_can_stuff',
            executable='ros2can_node',
            output='screen',
        ),
    ])
