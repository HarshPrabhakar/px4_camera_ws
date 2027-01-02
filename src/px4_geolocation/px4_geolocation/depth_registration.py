"""Forward projection with nearest-surface visibility in the RGB optical frame."""
import numpy as np


class Registration:
    def __init__(self, depth, rgb):
        self.depth, self.rgb = depth, rgb
        self.shift = depth.transform_to(rgb)[:3, 3].astype(np.float32)
        ratio = rgb.focal / depth.focal
        # Cache the depth ray coordinates multiplied by the RGB focal length.
        self.u = (np.arange(depth.width, dtype='f') - depth.width/2) * ratio
        self.v = (np.arange(depth.height, dtype='f') - depth.height/2)[:, None] * ratio

        # One synchronous registration callback per instance. Reuse scratch
        # arrays, never the caller's image or a previously returned map.
        shape = (depth.height, depth.width)
        self.clean, self.forward, self.inverse, self.coord = (
            np.empty(shape, np.float32) for _ in range(4))
        self.x, self.y = (np.empty(shape, np.int32) for _ in range(2))
        self.pixel_shift = self.shift[:2] * rgb.focal

    def __call__(self, z, out=None):
        src, dst = self.depth, self.rgb
        if z.shape != (src.height, src.width):
            raise ValueError('Depth dimensions disagree with calibration')
        valid = np.isfinite(z) & (z > src.near) & (z < src.far)
        clean, forward, inverse = self.clean, self.forward, self.inverse
        np.copyto(clean, z, casting='unsafe')
        clean[~valid] = 0.
        np.add(clean, self.shift[2], out=forward)
        valid &= (forward > dst.near) & (forward < dst.far)
        inverse.fill(0.)
        np.divide(1., forward, out=inverse, where=valid)
        for ray, shift, extent, index in ((self.u, self.pixel_shift[0], dst.width, self.x),
                                           (self.v, self.pixel_shift[1], dst.height, self.y)):
            np.multiply(ray, clean, out=self.coord)
            self.coord += shift
            self.coord *= inverse
            self.coord += extent/2
            np.rint(self.coord, out=self.coord)
            np.copyto(index, self.coord, casting='unsafe')
            valid &= (index >= 0) & (index < extent)
        shape = (dst.height, dst.width)
        result = np.empty(shape, dtype='<f4') if out is None else out
        if result.shape != shape or result.dtype != '<f4' or not result.flags.c_contiguous:
            raise ValueError('Expected contiguous RGB-sized float32 output')
        result.fill(np.nan)
        # fmin ignores the initial NaN and resolves collisions independently of input order.
        self.y *= dst.width
        self.y += self.x
        np.fmin.at(result.ravel(), self.y[valid], forward[valid])
        return result


def sample_box(registered, box, minimum=5, limits=(0., np.inf)):
    """Median axial Z and inlier count in a box's central third, or None."""
    x, y, right, bottom = box
    if not 0 <= x < right <= registered.shape[1] or not 0 <= y < bottom <= registered.shape[0]:
        return None
    dx, dy = (right-x)//3, (bottom-y)//3
    patch = registered[y+dy:bottom-dy, x+dx:right-dx]
    values = patch[np.isfinite(patch) & (patch > limits[0]) & (patch < limits[1])]
    if values.size < minimum:
        return None
    median = np.median(values)
    delta = np.abs(values-median)
    # Do not average two equally supported, widely separated surfaces.
    mad = np.median(delta)
    if mad > max(.25, .10*median):
        return None
    good = values[delta <= max(.05, 3*1.4826*mad)]
    if good.size < minimum:
        return None
    return float(np.median(good)), int(good.size)
