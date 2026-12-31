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

    def __call__(self, z):
        src, dst = self.depth, self.rgb
        if z.shape != (src.height, src.width):
            raise ValueError('Depth dimensions disagree with calibration')
        valid = np.isfinite(z) & (z > src.near) & (z < src.far)
        clean = np.where(valid, z, 0.).astype(np.float32, copy=False)
        tx, ty, tz = self.shift
        forward = clean + tz
        valid &= (forward > dst.near) & (forward < dst.far)
        inverse = np.divide(1., forward, out=np.zeros_like(forward), where=valid)
        x = np.rint((self.u*clean + dst.focal*tx)*inverse + dst.width/2).astype(np.int32)
        y = np.rint((self.v*clean + dst.focal*ty)*inverse + dst.height/2).astype(np.int32)
        valid &= (x >= 0) & (x < dst.width) & (y >= 0) & (y < dst.height)
        result = np.full((dst.height, dst.width), np.nan, dtype='<f4')
        # fmin ignores the initial NaN and resolves collisions independently of input order.
        np.fmin.at(result.ravel(), (y*dst.width+x)[valid], forward[valid])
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
    if np.median(delta) > max(.25, .10*median):
        return None
    good = values[delta <= max(.05, 3*1.4826*np.median(delta))]
    if good.size < minimum:
        return None
    return float(np.median(good)), int(good.size)
