"""Single-frame instance segmentation and RGB-D pose prediction, without ROS."""
from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
from time import perf_counter

import cv2
import numpy as np

from ffw_yopo.geometry import Pose


class F2GPredictor:
    def __init__(self, weights=None, threshold=.30, batch=False, labels='', fp16=False,
                 crop_size=336):
        from f2g_pose import PoseEstimator
        from ultralytics import YOLO

        assets = Path(os.environ['F2G_ASSETS'])
        repo = assets / 'F2G-Pose'
        weights = Path(weights or assets / 'yolo11n-seg.pt')
        if not weights.is_file():
            raise FileNotFoundError(weights)
        self.segment = YOLO(weights)
        if self.segment.task != 'segment':
            raise ValueError('An instance segmentation checkpoint is required')
        requested = {s.strip().lower() for s in labels.split(',') if s.strip()}
        self.classes = {idx: name.lower() for idx, name in self.segment.names.items()
                        if not requested or name.lower() in requested}
        unknown = requested.difference(self.classes.values())
        if unknown:
            raise ValueError(f'Labels missing from segmentation checkpoint: {sorted(unknown)}')
        if not self.classes or not 0 < threshold <= 1:
            raise ValueError('Check segmentation labels and confidence threshold')
        self.threshold = threshold
        if crop_size not in (224, 288, 336):
            raise ValueError('Use crop_size 224, 288 or 336')
        self.crop_size = crop_size
        self.batch = batch
        self.fp16 = fp16
        self.pool = ThreadPoolExecutor(max_workers=6) if batch else None
        self.estimator = PoseEstimator(
            repo / 'weights/f2g-pose.pt',
            radio_repository=repo / 'third_party_local/RADIO',
            radio_checkpoint=repo / 'weights/radio-v2.5-l_half.pth.tar')
        self.estimator.config['image_size'] = crop_size
        if fp16:
            self.estimator.model.base_model.radio_encoder.model.half()

    def close(self):
        if self.pool is not None:
            self.pool.shutdown()

    def _batch(self, observations):
        # The public decode method reads item zero. Slice each head and restore
        # each crop's own 3D centre after one batched model call.
        import torch
        estimator = self.estimator
        with estimator.lock, torch.cuda.device(estimator.device), torch.inference_mode():
            inputs = [obs.tensors(estimator.device) for obs in observations]
            tensors = [torch.cat(parts, dim=0) for parts in zip(*inputs)]
            with torch.autocast('cuda', dtype=torch.float16, enabled=self.fp16):
                heads = estimator.model(*tensors, return_shape=False)
            # Keep the rotation orthonormalization and all ROS geometry in FP32.
            heads = [None if h is None else h.float() for h in heads]
            results = []
            for index, obs in enumerate(observations):
                item = [None if h is None else h[index:index+1] for h in heads]
                results.append(estimator.decode(item, obs.center))
            return results

    def _forward(self, observations):
        if not self.batch and not self.fp16:
            return [self.estimator.forward(obs, return_shape=False) for obs in observations]
        # Bound peak VRAM on the 6 GiB laptop when many classes are visible.
        outputs = []
        limit = 6 if self.batch else 1
        for start in range(0, len(observations), limit):
            outputs.extend(self._batch(observations[start:start+limit]))
        return outputs

    def predict(self, bgr, depth, k, depth_scale, on_segment=None):
        start = perf_counter()
        # retina_masks undoes letterboxing and crops each mask on the input grid.
        result = self.segment.predict(bgr, imgsz=640, device=0, conf=self.threshold,
                                      classes=list(self.classes), retina_masks=True,
                                      verbose=False)[0].cpu()
        segmented = perf_counter()
        if on_segment is not None:
            on_segment(result)
        preparing = perf_counter()
        observations, instances, rejected = [], [], []
        if result.masks is not None:
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            masks = result.masks.data.numpy()
            # Parallelize the neighbour search only when few crops share the CPU.
            workers = max(1, 4 // max(1, len(masks)))
            frame = None
            if self.batch:
                from .crop import Frame
                frame = Frame(rgb, depth, k, depth_scale, self.crop_size, self.estimator.seed)

            def prepare(mask):
                try:
                    if frame is not None:
                        return frame.prepare(mask, workers)
                    return self.estimator.preprocess(rgb, depth, k, mask, depth_scale)
                except ValueError as error:
                    return error

            # map preserves instance order even when sparse masks finish first.
            crops = (self.pool.map(prepare, masks) if self.pool and len(masks) > 1
                     else map(prepare, masks))
            for box, obs in zip(result.boxes, crops, strict=True):
                label = self.classes[int(box.cls.item())]
                bbox = box.xyxy[0].numpy()
                if isinstance(obs, ValueError):
                    rejected.append(f'{label} {bbox.tolist()}: {obs}')
                    continue
                observations.append(obs)
                instances.append((label, float(box.conf.item()), bbox))
        prepared = perf_counter()
        outputs = self._forward(observations)
        poses = []
        for (label, score, bbox), output in zip(instances, outputs, strict=True):
            r, t, size = output['rotation'], output['translation_m'], output['size_m']
            if (np.any(size <= 0) or t[2] <= 0
                    or not np.isclose(np.linalg.det(r), 1., atol=.005)):
                rejected.append(f'{label} {bbox.tolist()}: invalid pose or dimensions')
                continue
            poses.append(Pose(label, score, r, t, size, bbox))
        return poses, dict(segment_ms=1000*(segmented-start),
                           preprocess_ms=1000*(prepared-preparing),
                           inference_ms=1000*(perf_counter()-prepared),
                           rejected=rejected)
