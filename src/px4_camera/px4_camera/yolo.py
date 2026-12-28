"""YOLOX-S COCO inference on OpenCV CPU or ncnn Vulkan."""
import sys
from pathlib import Path

import cv2
import numpy as np

INPUT_W, INPUT_H = 512, 384
# COCO can classify a pickup as either car or truck.
CLASSES = {0: 'person', 2: 'car', 7: 'truck'}


def prediction_grid(width=INPUT_W, height=INPUT_H):
    grids = []
    for stride in (8, 16, 32):
        y, x = np.indices((height // stride, width // stride))
        grids.append(np.column_stack((x.ravel(), y.ravel(), np.full(x.size, stride))))
    return np.vstack(grids).astype(np.float32)


GRID = prediction_grid()


def decode(rows, scale, width, height, threshold, cells=GRID):
    """Convert cell offsets and log sizes back into original image pixels."""
    # A class score cannot exceed the objectness probability.
    candidates = rows[:, 4] >= threshold
    rows, cells = rows[candidates], cells[candidates]
    labels = rows[:, 5:].argmax(axis=1)
    scores = rows[:, 4] * rows[np.arange(len(rows)), labels + 5]
    valid = (scores >= threshold) & np.isin(labels, list(CLASSES))
    grid = cells[valid]
    stride = grid[:, 2:] / scale
    centers = (rows[valid, :2] + grid[:, :2]) * stride
    sizes = np.exp(rows[valid, 2:4]) * stride
    corners = np.hstack((centers - sizes / 2, centers + sizes / 2))
    corners = np.clip(corners, 0, [width, height, width, height]).round().astype(int)
    labels, scores = labels[valid], scores[valid]
    # Suppress duplicate vehicle boxes together, keeping overlapping people.
    for group in ((0,), (2, 7)):
        ids = np.flatnonzero(np.isin(labels, group))
        if not len(ids):
            continue
        boxes = corners[ids].copy()
        boxes[:, 2:] -= boxes[:, :2]
        keep = cv2.dnn.NMSBoxes(boxes.tolist(), scores[ids].tolist(), 0.0, 0.45)
        for i in ids[np.asarray(keep, dtype=int).ravel()]:
            x1, y1, x2, y2 = corners[i].tolist()
            if x2 > x1 and y2 > y1:
                yield CLASSES[labels[i]], float(scores[i]), (x1, y1, x2, y2)


class Yolo:
    def __init__(self, path, device='auto'):
        self.path = path
        self.device = device
        self.gpu = None
        if device != 'cpu':
            try:
                from .gpu import VulkanYolo
                self.gpu = VulkanYolo(Path(path).parent / 'gpu')
            except (ImportError, OSError, RuntimeError, AttributeError) as exc:
                self.use_cpu(exc)
        else:
            self.use_cpu()

    def use_cpu(self, error=None):
        if error is not None:
            if self.device == 'gpu':
                raise SystemExit(f'GPU unavailable: {error}') from error
            print(f'Using CPU: {error}', file=sys.stderr)
        self.gpu = None
        self.net = cv2.dnn.readNetFromONNX(self.path)

    @property
    def backend(self):
        return 'GPU' if self.gpu else 'CPU'

    def detect(self, image, threshold):
        height, width = image.shape[:2]
        if self.gpu:
            try:
                rows, grid, scale = self.gpu.infer(image)
                return list(decode(rows, scale, width, height, threshold, grid))
            except (RuntimeError, ValueError) as exc:
                self.use_cpu(exc)
        scale = min(INPUT_W / width, INPUT_H / height)
        w, h = max(1, int(width * scale)), max(1, int(height * scale))
        # YOLOX uses unnormalized BGR pixels and bottom/right padding.
        canvas = np.full((INPUT_H, INPUT_W, 3), 114, np.uint8)
        canvas[:h, :w] = cv2.resize(image, (w, h))
        self.net.setInput(cv2.dnn.blobFromImage(canvas))
        return list(decode(self.net.forward()[0], scale, width, height, threshold))
