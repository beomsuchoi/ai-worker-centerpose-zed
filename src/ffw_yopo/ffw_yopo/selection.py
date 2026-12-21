"""Optional per-frame candidate selection. Never replay an old pose."""
import numpy as np


def overlap(a, b):
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    inter = np.maximum(0., np.minimum(a[2:], b[2:]) - np.maximum(a[:2], b[:2])).prod()
    union = (a[2:]-a[:2]).prod() + (b[2:]-b[:2]).prod() - inter
    return inter / union if union > 0. else 0.


class Selection:
    """Use current detections with score hysteresis and repeated box evidence."""
    def __init__(self, threshold):
        if not 0. <= threshold <= 1.:
            raise ValueError('threshold must be in [0,1]')
        self.threshold = threshold
        self.pending = []
        self.minimum = threshold * .5
        self.anchors = []
        self.previous_boxes = []
        self.previous_stamp = None

    def select(self, candidates, stamp_ns):
        recent = [(t, p) for t, p in self.anchors if 0 < stamp_ns - t <= 800_000_000]
        consecutive = (self.previous_stamp is not None
                       and 0 < stamp_ns - self.previous_stamp <= 400_000_000)
        previous = self.previous_boxes if consecutive else []
        self.previous_stamp = stamp_ns
        self.previous_boxes = []
        self.pending = []
        keep, updated = [], []
        for cur in sorted(candidates, key=lambda p: -p.score):
            if cur.score < self.minimum and (
                    cur.label != 'box' or cur.score < self.minimum * .5):
                continue
            if any(cur.label == p.label and overlap(cur.bbox, p.bbox) > .80 for p in keep):
                continue
            matches = [(overlap(cur.bbox, p.bbox), i) for i, (_, p) in enumerate(recent)
                       if p.label == cur.label and abs(cur.position[2]-p.position[2])
                       < .20 * p.position[2]]
            iou, index = max(matches, default=(0., -1))
            matched = recent.pop(index) if iou >= .65 else None
            repeated_box = False
            if cur.label == 'box':
                # A weak box needs two actual, spatially consistent predictions.
                self.previous_boxes.append(cur)
                for i, old in enumerate(previous):
                    if (overlap(cur.bbox, old.bbox) >= .80
                            and abs(cur.position[2] - old.position[2]) < .12 * old.position[2]):
                        repeated_box = True
                        previous.pop(i)
                        break
            if cur.score < self.minimum:
                # Not in the RGB results. May qualify with two measured faces.
                if repeated_box and all(overlap(cur.bbox, p.bbox) < .65 for p in keep + self.pending):
                    self.pending.append(cur)
                continue
            if cur.score >= self.threshold:
                updated.append((stamp_ns, cur))
            elif matched is not None:
                updated.append(matched)
            elif not repeated_box:
                continue
            keep.append(cur)
        self.anchors = updated
        return sorted(keep, key=lambda p: p.bbox[0])
