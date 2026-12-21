"""HouseCat6D inference. This module has no ROS dependency."""
import os
from pathlib import Path
import sys
import time

import numpy as np

from .geometry import TARGETS, decode

ASSETS = Path(os.environ.get(
    'YOPO_ASSETS', '/workspaces/isaac_ros-dev/isaac_ros_assets/yopo'))


class Predictor:
    def __init__(self, threshold=0.30, fp16=False, input_width=640, cuda_graph=False):
        if not 0.0 <= threshold <= 1.0:
            raise ValueError('threshold must be in [0,1]')
        repo = ASSETS / 'YOPO'
        checkpoint = ASSETS / 'housecat6d_yopo_swinl.pth'
        if not checkpoint.is_file():
            raise FileNotFoundError(f'Run scripts/install.sh first: {checkpoint}')
        sys.path.insert(0, str(repo))
        import torch
        from mmcv.transforms import Compose
        from yopo.apis import init_detector
        from yopo.utils import register_all_modules

        if not torch.cuda.is_available():
            raise RuntimeError('No CUDA GPU visible in Isaac ROS container')
        torch.set_num_threads(2)
        register_all_modules()
        self.model = init_detector(
            repo / 'configs/yopo/housecat6d_yopo_swinl.py', str(checkpoint),
            device='cuda:0', palette='random')
        classes = self.model.dataset_meta['classes']
        if any(classes[idx].lower() != name for idx, name in TARGETS.items()):
            raise ValueError(f'Unexpected checkpoint labels: {classes}')
        # Preserve original intrinsics. The YOPO head undoes scale_factor on
        # centers_2d before back-projecting them with the original matrix.
        if not 320 <= input_width <= 960:
            raise ValueError('input_width must be in [320, 960]')
        pipeline = self.model.cfg.test_pipeline
        for op in pipeline:
            if op.type == 'ResizeforPose':
                op.scale = (input_width, input_width * 3 // 4)
        self.pipeline = Compose([op for op in pipeline if op.type not in
                                 ('LoadImageFromFile', 'Load9DPoseAnnotations')])
        self.threshold = threshold
        self.fp16 = fp16
        self.torch = torch
        self.best = {}
        self.graph_enabled = cuda_graph
        self.graph = None

    def predict(self, bgr, k):
        torch = self.torch
        start = time.perf_counter()
        shape = bgr.shape[:2]
        data = self.pipeline(dict(
            img=bgr, img_id=0, img_shape=shape, ori_shape=shape,
            intrinsic=np.asarray(k, dtype=np.float32).tolist()))
        batch = dict(inputs=[data['inputs']], data_samples=[data['data_samples']])
        with torch.inference_mode(), torch.autocast(
                'cuda', enabled=self.fp16, cache_enabled=not self.graph_enabled):
            if self.graph_enabled:
                from .fast import Graph
                prepared = self.model.data_preprocessor(batch, False)
                inputs, samples = prepared['inputs'], prepared['data_samples']
                if self.graph is None or self.graph.x.shape != inputs.shape:
                    self.graph = None
                    self.graph = Graph(self.model, inputs, samples)
                features = self.graph(inputs)
                instances = self.model.bbox_head.predict_by_feat(
                    *features, batch_img_metas=[samples[0].metainfo], rescale=True)[0]
            else:
                instances = self.model.test_step(batch)[0].pred_instances
        # CPU transfer synchronizes all GPU work before the latency measurement.
        pred = instances.cpu().numpy()
        self.best = {name: float(pred.scores[pred.labels == idx].max(initial=0.))
                     for idx, name in TARGETS.items()}
        poses = decode(pred.labels, pred.scores, pred.T, pred.sizes,
                       pred.bboxes, self.threshold)
        return poses, (time.perf_counter() - start) * 1000


def main():
    import argparse
    import cv2
    from .visualization import draw
    parser = argparse.ArgumentParser(description='One rectified BGR/RGB file, no ROS')
    parser.add_argument('image')
    parser.add_argument('output')
    parser.add_argument('--intrinsics', nargs=4, type=float, required=True,
                        metavar=('FX', 'FY', 'CX', 'CY'))
    parser.add_argument('--threshold', type=float, default=0.30)
    parser.add_argument('--fp16', action='store_true')
    parser.add_argument('--input-width', type=int, default=640)
    parser.add_argument('--runs', type=int, default=1)
    args = parser.parse_args()
    image = cv2.imread(args.image)
    if image is None or args.runs < 1:
        parser.error('Provide a readable image and positive --runs')
    fx, fy, cx, cy = args.intrinsics
    k = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], dtype=float)
    predictor = Predictor(args.threshold, args.fp16, args.input_width)
    for _ in range(args.runs):
        poses, ms = predictor.predict(image, k)
        print(f'{ms:.1f} ms, max scores {predictor.best}, poses {poses}')
    print('Peak GPU allocated MiB', predictor.torch.cuda.max_memory_allocated() / 2**20)
    if not cv2.imwrite(args.output, draw(image, k, poses, 0., ms)):
        raise OSError(args.output)


if __name__ == '__main__':
    main()
