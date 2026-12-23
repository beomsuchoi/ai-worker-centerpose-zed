"""Short-lived camera-frame identities. Missing measurements never produce poses."""
from dataclasses import dataclass, replace

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial.transform import Rotation, Slerp

from .geometry import Pose
from .selection import overlap


@dataclass
class Track:
    raw: Pose
    stamp: int
    filtered: Pose | None = None
    filtered_at: int = 0


class Tracker:
    def __init__(self, max_age_ns=450_000_000):
        self.max_age_ns = max_age_ns
        self.tracks = {}
        self.next_id = 1
        self.frame = None
        self.stamp = None

    def assign(self, poses, stamp, frame):
        """Match instances globally by class, 2D overlap and raw 3D centre."""
        if frame != self.frame or (self.stamp is not None and stamp <= self.stamp):
            self.tracks.clear()
        self.frame, self.stamp = frame, stamp
        self.tracks = {i: t for i, t in self.tracks.items() if stamp-t.stamp <= self.max_age_ns}
        ids = list(self.tracks)
        cost = np.full((len(poses), len(ids)), 1e4)
        for j, pose in enumerate(poses):
            for k, ident in enumerate(ids):
                old = self.tracks[ident].raw
                if old.label != pose.label:
                    continue
                iou = overlap(old.bbox, pose.bbox)
                dist = np.linalg.norm(old.position.astype(float)-pose.position)
                if dist < .16 and (iou > .15 or dist < .045):
                    cost[j, k] = 1.-iou + dist/.12
        rows, cols = linear_sum_assignment(cost)
        matches = {j: ids[k] for j, k in zip(rows, cols) if cost[j, k] < 1e4}
        output = []
        for j, pose in enumerate(poses):
            ident = matches.get(j)
            if ident is None:
                ident = self.next_id
                self.next_id += 1
                self.tracks[ident] = Track(pose, stamp)
            track = self.tracks[ident]
            track.raw, track.stamp = pose, stamp
            output.append(replace(pose, track_id=ident))
        return output

    def smooth(self, pose):
        """Filter only current depth measurements. A large movement resets the filter."""
        track = self.tracks[pose.track_id]
        old = track.filtered
        dt = (track.stamp - track.filtered_at) * 1e-9
        if old is not None and 0 < dt < .30:
            distance = np.linalg.norm(pose.position - old.position)
            if distance < .04:
                rotations = Rotation.from_matrix([old.rotation, pose.rotation])
                # Slerp takes the short quaternion arc across the +/-180 degree wrap.
                angle = (rotations[0].inv() * rotations[1]).magnitude()
                gain = max(1.-np.exp(-dt/.25), min(1., distance/.025))
                turn = max(gain, min(1., angle/.38))
                pose = replace(pose,
                               position=old.position + gain*(pose.position-old.position),
                               size=old.size + gain*(pose.size-old.size),
                               rotation=Slerp([0., 1.], rotations)(turn).as_matrix())
        track.filtered, track.filtered_at = pose, track.stamp
        return pose
