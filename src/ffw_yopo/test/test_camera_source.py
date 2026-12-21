"""Check camera ownership without opening a device or connecting to the robot."""
from pathlib import Path
import shutil
import subprocess

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import get_launch_description_from_python_launch_file
import pytest


ROOT = Path(__file__).resolve().parents[3]


@pytest.fixture
def run_pose(tmp_path):
    # The stub records the real wrapper's choice before ROS or a driver starts.
    script = tmp_path / 'scripts/run_pose.sh'
    script.parent.mkdir()
    shutil.copy2(ROOT / 'scripts/run_pose.sh', script)
    (tmp_path / 'zenoh_env.sh').write_text('echo zenoh\n')
    for name in ('ffw_yopo/scripts/live.sh', 'zedm_centerpose_eval/scripts/run_model.sh',
                 'zedm_centerpose_eval/scripts/run_robot.sh'):
        stub = tmp_path / 'src' / name
        stub.parent.mkdir(parents=True, exist_ok=True)
        stub.write_text('#!/bin/bash\necho "${0##*/}"\nprintf "%s\\n" "$@"\n')
        stub.chmod(0o755)

    def run(*args):
        return subprocess.run([script, *args], capture_output=True, text=True)

    return run


@pytest.mark.parametrize('args,robot,start', [
    ([], True, False),
    (['camera_source:=robot'], True, False),
    (['use_camera:=false'], True, False),
    (['camera_source:=local'], False, True),
    (['use_camera:=true'], False, True),
    (['camera_source:=local', 'use_camera:=false'], False, False),
])
def test_yopo_camera(run_pose, args, robot, start):
    result = run_pose('pose_backend:=yopo', *args)
    assert result.returncode == 0, result.stderr
    lines = result.stdout.splitlines()
    assert 'live.sh' in lines
    assert ('zenoh' in lines) == robot
    assert ('image_topic:=/zed/zed_node/left/image_rect_color' in lines) == robot
    assert ('info_topic:=/zed/zed_node/left/camera_info' in lines) == robot
    assert [v for v in lines if v.startswith('use_camera:=')] == [
        'use_camera:=' + str(start).lower()]


def test_robot_cannot_open_local_camera(run_pose):
    result = run_pose('pose_backend:=yopo', 'use_camera:=true', 'camera_source:=robot')
    assert result.returncode == 2
    assert 'live.sh' not in result.stdout


def test_centerpose_still_defaults_to_local(run_pose):
    assert 'run_model.sh' in run_pose('bottle', '0.21').stdout
    assert 'run_robot.sh' in run_pose('camera_source:=robot', 'bottle', '0.21').stdout


def test_direct_launch_needs_opt_in_for_zed():
    path = ROOT / 'src/ffw_yopo/launch/yopo.launch.py'
    launch = get_launch_description_from_python_launch_file(str(path))
    context = LaunchContext()
    for action in launch.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    camera, = [a for a in launch.entities if isinstance(a, IncludeLaunchDescription)]
    assert not camera.condition.evaluate(context)
    context.launch_configurations['use_camera'] = 'true'
    assert camera.condition.evaluate(context)
