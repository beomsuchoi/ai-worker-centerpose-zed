"""Top-down transfer geometry in base_link, metres."""
from dataclasses import dataclass

import numpy as np
import yaml

from .geometry import require


def destination(value):
    try:
        values = yaml.safe_load(value) if isinstance(value, str) else value
        point = np.asarray(values, dtype=float)
    except (TypeError, ValueError, yaml.YAMLError) as exc:
        raise ValueError('Place XY must be [x, y] in metres') from exc
    require(point.shape == (2,) and np.isfinite(point).all(),
            'Place XY must be [x, y] in metres')
    return point


@dataclass(frozen=True)
class Placement:
    up: np.ndarray
    hover: np.ndarray
    release: np.ndarray
    center: np.ndarray


def placement(item, xy, distance, clearance, z_offset=0.):
    """Keep captured grasp Z and the vector from the TCP to the cuboid centre."""
    grasp = item.grasp
    shift = np.r_[xy - item.center[:2], z_offset]
    release = grasp.position + shift
    high = max(grasp.lift_z, grasp.position[2] + distance, release[2] + clearance)
    up = np.r_[grasp.position[:2], high]
    hover = np.r_[release[:2], high]
    require(np.linalg.norm(shift[:2]) > .003, 'Destination overlaps pick location')
    return Placement(up, hover, release, item.center + shift)
