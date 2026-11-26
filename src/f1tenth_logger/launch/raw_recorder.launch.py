"""Launches raw_recorder_node: one rosbag2 + one ZED SVO2 per session.

The `raw_recorder` component of components.yaml (supervisor: enable_raw_recorder,
the teleop_hydra profile). By hand, with the stack up:

    ros2 launch f1tenth_logger raw_recorder.launch.py preset:=hydra

Ctrl-C ends the session (bag closed with metadata.yaml, SVO stopped). See
f1tenth_logger/raw_recorder_node.py and config/raw_recorder_presets.yaml.

The arguments are operational knobs of this launch file only, with plain
defaults here (the convention of mission_logger.launch.py): the only
stack-wide value is enable_raw_recorder, which lives in stack_params.yaml and
which the supervisor reads.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [
        DeclareLaunchArgument(
            'preset', default_value='hydra',
            description='Preset of config/raw_recorder_presets.yaml: the topics of the bag '
                        'and whether the ZED records its SVO2.'),
        DeclareLaunchArgument(
            'root_dir', default_value=os.path.expanduser('~/f1tenth_archive/raw'),
            description='Sessions go to <root_dir>/<YYYY-mm-ddTHH-MM-SS>_<preset>/. Outside '
                        "the mission archive's complete/, which f1tenth-archive.service "
                        'rsyncs: a session is GBs.'),
        DeclareLaunchArgument(
            'svo', default_value='true',
            description='false: no SVO even when the preset asks for it (bag only).'),
        DeclareLaunchArgument(
            'storage_id', default_value='mcap',
            description='rosbag2 storage plugin: mcap (registered in the car image); '
                        'falls back to sqlite3 with a warning if it is not.'),
        DeclareLaunchArgument(
            'split_gb', default_value='4.0',
            description='Start a new bag file every this many GB (0: one file). A killed '
                        'recorder loses at most the index of the open file '
                        '(ros2 bag reindex).'),
        DeclareLaunchArgument(
            'min_free_gb', default_value='20.0',
            description='No session below this much free disk; a running session ends '
                        'when free space falls below it.'),
        DeclareLaunchArgument(
            'svo_wait_sec', default_value='120.0',
            description="How long to wait for the ZED's start_svo_rec service after start."),
    ]

    node = Node(
        package='f1tenth_logger',
        executable='raw_recorder_node',
        name='raw_recorder_node',
        output='screen',
        parameters=[{
            'preset': ParameterValue(LaunchConfiguration('preset'), value_type=str),
            'root_dir': ParameterValue(LaunchConfiguration('root_dir'), value_type=str),
            'svo': ParameterValue(LaunchConfiguration('svo'), value_type=bool),
            'storage_id': ParameterValue(LaunchConfiguration('storage_id'), value_type=str),
            'split_gb': ParameterValue(LaunchConfiguration('split_gb'), value_type=float),
            'min_free_gb': ParameterValue(LaunchConfiguration('min_free_gb'), value_type=float),
            'svo_wait_sec': ParameterValue(LaunchConfiguration('svo_wait_sec'),
                                           value_type=float),
        }],
    )

    return LaunchDescription([
        *args,
        # The recorder finds its topics in the ROS graph: under the Discovery
        # Server only a super client is told about the other participants'
        # topics (mission_logger.launch.py). Scoped to this launch tree.
        SetEnvironmentVariable('ROS_SUPER_CLIENT', 'TRUE'),
        node,
    ])
