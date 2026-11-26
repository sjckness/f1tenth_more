import os
from glob import glob

from setuptools import setup

package_name = 'f1tenth_logger'

setup(
    name=package_name,
    version='0.2.0',
    # test_campaign is its own subpackage so no module of the test-campaign
    # logger can collide with the mission logger's (see its __init__).
    packages=[package_name, package_name + '.test_campaign'],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='andreas',
    maintainer_email='andreas21steffens@gmail.com',
    description='Post-mission run logging and analysis for the F1TENTH stack: '
                'per-mission rosbag2 recording plus the replay/report tooling '
                'that reads those bags back.',
    license='MIT',
    # extras_require, NOT the tests_require this workspace's older setup.py
    # files carried: modern setuptools does not recognize tests_require (it
    # warns "Unknown distribution option" and ignores it), and colcon's
    # ament_python test step only invokes pytest for a package that declares a
    # 'test' extra. Without this it falls back to `setup.py test`, which runs
    # unittest discovery, finds nothing, and reports "Ran 0 tests ... OK" --
    # a green result that has tested nothing at all. Verified both ways on
    # this package. mpc_controller is the one package in this workspace that
    # already had it, which is why it is also the one whose tests actually run
    # under colcon test.
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            # mission_logger_node is the name mission_logger.launch.py has
            # always invoked; mission_logger is the shorter alias the runs/
            # analyze_run CLI pair is named to match. Same main(), two names,
            # so moving the package did not break the launch file.
            'mission_logger_node = f1tenth_logger.mission_logger_node:main',
            'mission_logger = f1tenth_logger.mission_logger_node:main',
            # One rosbag2 + one ZED SVO2 per session, for manual driving (the
            # raw_recorder component, teleop_hydra profile).
            'raw_recorder_node = f1tenth_logger.raw_recorder_node:main',
            # Was invoked as `python3 scripts/mission_replay_video.py`. That
            # path no longer exists, so it gets a console script rather than
            # silently losing its manual entry point.
            'mission_replay_video = f1tenth_logger.mission_replay_video:main',
            # Stdlib-only CLI over the manifest index -- deliberately usable on
            # a machine with no bags and no ROS sourced (see runs_db's docstring).
            'runs = f1tenth_logger.runs_cli:main',
            # bag -> parquet (needs ROS) and parquet -> MP4 (needs none);
            # mission_replay_video composes both for the one-step path.
            'mission_extract = f1tenth_logger.mission_extract:main',
            'mission_render = f1tenth_logger.mission_render:main',
            # Recorded perception debug JPEGs -> MP4, straight from the bag's
            # sqlite3 file; needs no ROS (see its docstring).
            'mission_debug_video = f1tenth_logger.mission_debug_video:main',
            # The run-report overlay stills (camera + scene mask + LiDAR) of
            # a recorded run, offline; mission_logger_node writes the same at
            # finalize. Needs no ROS either.
            'mission_overlay = f1tenth_logger.mission_overlay:main',
            # The test-campaign logger (f1tenth_logger/test_campaign/,
            # TEST_CAMPAIGN.md). Started by hand only, never by a bringup.
            'test_campaign_logger = f1tenth_logger.test_campaign.logger_node:main',
            'test_campaign_trigger = f1tenth_logger.test_campaign.trigger:main',
            'test_campaign_export = f1tenth_logger.test_campaign.export_campaign_csv:main',
            'test_campaign_analyze = f1tenth_logger.test_campaign.analyze_tests:main',
            # Per-test corridor figure, from corridors.jsonl + kinematics.csv.
            # analyze_tests --corridor-plots calls the same code in-process.
            'test_campaign_corridor_plot = '
            'f1tenth_logger.test_campaign.corridor_plot:main',
        ],
    },
)
