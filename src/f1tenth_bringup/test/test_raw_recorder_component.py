"""
The raw_recorder component (f1tenth_logger): registered, its own, off by default.

raw_recorder_node writes GBs per minute (a rosbag2 of images and the ZED's
SVO2), so it must never start unless enable_raw_recorder says so (a launch
argument of supervisor_bringup, default from stack_params.yaml, set by the
teleop_hydra profile), and must not share a component with anything else:
restarting it closes a session and opens a new one, and that must not touch
any other node.

YAML, text and set checks; the supervisor module is imported (rclpy must be
importable), never instantiated.
"""
import os
import sys

import yaml

sys.path.insert(0, os.path.join(
    os.path.dirname(__file__), '..', 'f1tenth_bringup'))

import component_supervisor_node  # noqa: E402, I100
from component_supervisor_node import (  # noqa: E402, I100
    _ALWAYS_AUTO_START, _CONDITIONAL_AUTO_START, _NEVER_AUTO_START, ComponentSupervisorNode)

_HERE = os.path.dirname(__file__)
_COMPONENTS_YAML = os.path.join(_HERE, '..', 'config', 'components.yaml')
_TELEOP_HYDRA = os.path.join(_HERE, '..', 'config', 'profiles', 'teleop_hydra.yaml')
_STACK_PARAMS = os.path.join(
    _HERE, '..', '..', 'f1tenth_params', 'config', 'stack_params.yaml')
_SUPERVISOR_BRINGUP = os.path.join(_HERE, '..', 'launch', 'supervisor_bringup.launch.py')

_GATES = {'use_behavior_tree': True, 'enable_wall_distance': False,
          'enable_swept_clearance': False, 'enable_comms': False,
          'enable_raw_recorder': True}


def _components():
    with open(_COMPONENTS_YAML) as f:
        return yaml.safe_load(f)['components']


def test_raw_recorder_is_a_component_of_its_own():
    entries = _components()['raw_recorder']
    assert entries == [{'package': 'f1tenth_logger', 'launch_file': 'raw_recorder.launch.py'}]
    for name, other in _components().items():
        if name != 'raw_recorder':
            assert 'raw_recorder.launch.py' not in [e['launch_file'] for e in other], name


def test_raw_recorder_is_gated_on_enable_raw_recorder():
    assert 'raw_recorder' not in _ALWAYS_AUTO_START
    assert 'raw_recorder' not in _NEVER_AUTO_START
    assert _CONDITIONAL_AUTO_START['raw_recorder'] == 'enable_raw_recorder'


def test_enable_raw_recorder_defaults_off():
    with open(_STACK_PARAMS) as f:
        assert yaml.safe_load(f)['enable_raw_recorder']['default'] is False


def test_enable_raw_recorder_is_a_supervisor_launch_argument():
    with open(_SUPERVISOR_BRINGUP) as f:
        sup = f.read()
    assert "get_default('enable_raw_recorder')" in sup
    assert "'enable_raw_recorder': LaunchConfiguration('enable_raw_recorder')" in sup
    assert 'enable_raw_recorder_la,' in sup


class _Supervisor:
    def __init__(self, enable_raw_recorder):
        self.enable_intelligence = False
        self.enable_comms = False
        self.enable_raw_recorder = enable_raw_recorder


def _auto_start(monkeypatch, gates, enable_raw_recorder):
    monkeypatch.setattr(component_supervisor_node, 'get_value', gates.__getitem__)
    return ComponentSupervisorNode._auto_start_set(_Supervisor(enable_raw_recorder))


def test_raw_recorder_follows_the_supervisor_parameter_not_the_yaml(monkeypatch):
    assert 'raw_recorder' not in _auto_start(monkeypatch, _GATES, enable_raw_recorder=False)
    started = _auto_start(monkeypatch, dict(_GATES, enable_raw_recorder=False),
                          enable_raw_recorder=True)
    assert started == _ALWAYS_AUTO_START | {'behavior', 'raw_recorder'}


def test_teleop_hydra_turns_it_on_and_the_autonomy_loggers_off():
    with open(_TELEOP_HYDRA) as f:
        profile = yaml.safe_load(f)
    args = profile['launch_arguments']
    assert args['enable_raw_recorder'] == 'true'
    assert args['enable_mission_logger'] == 'false'
    assert args['enable_intelligence'] == 'false'
    assert profile['component_args']['raw_recorder']['preset'] == 'hydra'
