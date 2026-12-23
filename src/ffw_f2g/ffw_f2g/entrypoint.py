"""Run the installed ROS executable in the inference environment."""
import os
from pathlib import Path
import sys


def main():
    assets = Path(os.environ.get(
        'F2G_ASSETS', '/workspaces/isaac_ros-dev/isaac_ros_assets/f2g')).resolve()
    python = assets / 'venv/bin/python'
    if not python.is_file():
        raise FileNotFoundError('Run bash src/ffw_f2g/scripts/install.sh first')
    os.environ['F2G_ASSETS'] = str(assets)
    os.environ.setdefault('YOLO_CONFIG_DIR', str(assets / 'ultralytics'))
    os.environ['PYTHONNOUSERSITE'] = '1'
    os.execv(str(python), [str(python), '-m', 'ffw_f2g.node', *sys.argv[1:]])
