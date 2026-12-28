"""Isolated NVIDIA Vulkan backend for the workspace YOLOX-S model."""
import sys

import numpy as np

from .yolo import prediction_grid


def focus(image):
    """Pack YOLOX's four interleaved pixel groups in training order."""
    h, w = image.shape[:2]
    packed = np.empty((12, h // 2, w // 2), np.float32)
    for index, (y, x) in enumerate(((0, 0), (1, 0), (0, 1), (1, 1))):
        packed[index*3:index*3+3] = image[y::2, x::2].transpose(2, 0, 1)
    return packed


def dynamic_graph(graph):
    """Replace unsupported Focus slices with packed input and infer grid sizes."""
    lines = graph.splitlines()
    layers, blobs = map(int, lines[1].split())
    prefix = [line.split()[0] for line in lines[2:9]]
    if prefix != ['Input', 'Split'] + ['Tensor.slice'] * 4 + ['Concat'] or lines[8].split()[-2] != '9':
        raise ValueError('Unexpected YOLOX model layout')
    lines[1:9] = [f'{layers-6} {blobs-9}', 'Input in0 0 1 9']
    for i, line in enumerate(lines):
        if line.startswith('Reshape') and line.endswith('1=85'):
            lines[i] = line.split(' 0=')[0] + ' 0=-1 1=85'
    return '\n'.join(lines) + '\n'


class VulkanYolo:
    def __init__(self, root):
        if not (root / 'native.param').exists():
            raise RuntimeError('Run ./scripts/setup_gpu.sh to enable Vulkan.')
        sys.path.insert(0, str(root))
        try:
            import ncnn
        finally:
            sys.path.pop(0)
        self.ncnn = ncnn
        for i in range(ncnn.get_gpu_count()):
            info = ncnn.get_gpu_info(i)
            if info.vendor_id() == 0x10de:
                break
        else:
            raise RuntimeError('No NVIDIA Vulkan device found')
        self.net = ncnn.Net()
        self.net.opt.use_vulkan_compute = True
        self.net.set_vulkan_device(i)
        self.net.opt.num_threads = 2
        if self.net.load_param(str(root / 'native.param')) or self.net.load_model(str(root / 'yolo.ncnn.bin')):
            raise RuntimeError('Failed to load Vulkan model')
        if not self.net.opt.use_vulkan_compute:
            raise RuntimeError('Vulkan compute is disabled')
        print('YOLOX Vulkan:', info.device_name(), flush=True)
        self.shape = None

    def infer(self, image):
        h, w = image.shape[:2]
        if self.shape != (h, w):
            self.shape = (h, w)
            self.grid = prediction_grid(w + (-w % 32), h + (-h % 32))
        if h % 32 or w % 32:
            image = np.pad(image, ((0, -h % 32), (0, -w % 32), (0, 0)), constant_values=114)
        pixels = focus(image)
        with self.net.create_extractor() as ex:
            if ex.input('9', self.ncnn.Mat(pixels)):
                raise RuntimeError('Vulkan input failed')
            status, out = ex.extract('out0')
            if status or out.h != len(self.grid) or out.w != 85:
                raise RuntimeError('Invalid Vulkan prediction shape')
            return np.asarray(out), self.grid, 1.0
