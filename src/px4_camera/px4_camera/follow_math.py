"""Geometry for one simulated target in the Baylands launch field (Gazebo ENU)."""
import math
import numpy as np

GROUND = -.33
GAP = 8.0               # horizontal metres, depth camera to target reference
MIN_GAP = 5.5
SPEED = 1.0
FIELD = (-16, 34, -19, 19)
DEPTH_ORIGIN = np.array([.136, .055, .207])
RGB_ORIGIN = np.array([.12, .03, .242])


def unit(angle):
    return np.array([math.cos(angle), math.sin(angle)])


def rotation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def project(point, pos, rot, origin, width, height, fov):
    # Gazebo camera axes are forward, left, up.
    x, y, z = rot.T @ (point - pos) - origin
    if x <= 0:
        return None
    focal = width / (2 * math.tan(fov / 2))
    u, v = round(width / 2 - focal*y/x), round(height / 2 - focal*z/x)
    if 0 <= u < width and 0 <= v < height:
        return u, v, x, focal
    return None


def depth_range(image, point, pos, rot, radius):
    """Surface range near the projected target centre. Reject inconsistent returns."""
    h, w = image.shape
    pixel = project(point, pos, rot, DEPTH_ORIGIN, w, h, 1.51843645)
    if not pixel:
        return None
    u, v, expected, focal = pixel
    patch = image[max(v-3, 0):v+4, max(u-3, 0):u+4]
    good = patch[np.isfinite(patch) & (abs(patch-expected) < radius)]
    if good.size < 12:
        return None
    return float(np.median(good)) * math.sqrt(1+((u-w/2)/focal)**2+((v-h/2)/focal)**2)


def obstruction(image):
    """Look for nearby surfaces within the forward flight corridor."""
    h, w = image.shape
    z = image[::4, ::4]
    focal = w / (2 * math.tan(1.51843645 / 2))
    yy, xx = np.nonzero(np.isfinite(z) & (z > 0) & (z < 3.5))
    distances = z[yy, xx]
    inside = ((np.abs((xx*4-w/2)*distances) < .95*focal) &
              (np.abs((yy*4-h/2)*distances) < .85*focal))
    return np.count_nonzero(inside) >= 4


def clear(point, obstacles, radius):
    x, y = point
    a, b, c, d = FIELD
    return (a+radius < x < b-radius and c+radius < y < d-radius and
            all(np.linalg.norm(point-center) > radius+r for center, r in obstacles))


def spawn_point(camera, yaw, obstacles, radius):
    for degrees in (0, 25, -25, 50, -50, 80, -80, 110, -110, 145, -145, 180):
        heading = yaw + math.radians(degrees)
        point = camera + GAP*unit(heading)
        if clear(point, obstacles, radius):
            return point, heading
    raise RuntimeError('No clear target spawn location in the field')


def motion(target, heading, keys, dt):
    turn = int('a' in keys) - int('d' in keys)
    drive = int('w' in keys) - int('s' in keys)
    heading += turn * dt * 1.15
    velocity = SPEED * drive * unit(heading)
    return target + velocity*dt, heading, velocity


def guidance(camera, yaw, target, target_velocity, obstacles, blocked):
    delta = target - camera
    gap = float(np.linalg.norm(delta))
    bearing = math.atan2(delta[1], delta[0])
    direction = unit(bearing)
    error = math.remainder(bearing-yaw, 2*math.pi)
    # Limit the turn rate and keep the stand-off radius while following lateral motion.
    aim = yaw + float(np.clip(error, -.38, .38))
    velocity = target_velocity + .75*(gap-GAP)*direction
    velocity *= min(1., 1.65/max(.001, np.linalg.norm(velocity)))
    if abs(error) > .45:
        return np.zeros(2), aim, 'Turning'
    if blocked and velocity @ direction > 0:
        return np.zeros(2), aim, 'Depth brake'
    if gap <= MIN_GAP and velocity @ direction > 0:
        return np.zeros(2), aim, 'Stand-off brake'
    # Permit egress from a field obstacle's buffer if already inside it at takeover.
    for center, radius in obstacles:
        offset = camera-center
        if np.linalg.norm(offset + velocity*1.5) < radius+1.2 and offset @ velocity < 0:
            return np.zeros(2), aim, 'Field brake'
    if not clear(camera + velocity*1.5, [], .8):
        return np.zeros(2), aim, 'Boundary brake'
    return velocity, aim, 'Following'
