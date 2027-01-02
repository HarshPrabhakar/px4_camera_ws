"""RViz geometry only. All coordinates are expressed in Baylands ENU metres."""
from collections import deque
import numpy as np
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA, Header
from visualization_msgs.msg import Marker as M, MarkerArray

from .registration_node import stamp
from .world_geometry import WORLD, OPTICAL, pose_transforms

GREEN = (.16, .96, .56)
YELLOW = (1., .79, .18)
RED = (1., .25, .27)
BLUE = (.20, .52, 1.)
CYAN = (.12, .85, .98)
WHITE = (.92, .96, 1.)
ORANGE = (1., .48, .19)


def point(xyz):
    return Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))


def xyz(p):
    return np.array([p.x, p.y, p.z])


def marker(header, layer, identity, kind, color, position=(0, 0, 0), size=.1, alpha=1.):
    # ByteTrack IDs are uint64, RViz marker IDs are signed int32.
    high, low = divmod(identity, 2**31)
    item = M(header=header, ns=layer if not high else f'{layer}/{high}', id=low, type=kind)
    item.lifetime.sec = 2
    item.pose.position = point(position)
    item.pose.orientation.w = 1.
    item.color = ColorRGBA(r=color[0], g=color[1], b=color[2], a=alpha)
    if np.isscalar(size):
        size = (size, size, size)
    item.scale.x, item.scale.y, item.scale.z = map(float, size)
    return item


def line(header, layer, identity, points, color, width=.03, strip=False, alpha=1.):
    item = marker(header, layer, identity, M.LINE_STRIP if strip else M.LINE_LIST,
                  color, size=width, alpha=alpha)
    item.points = [point(p) for p in points]
    return item


def text(header, layer, identity, p, label, color, size):
    item = marker(header, layer, identity, M.TEXT_VIEW_FACING, color, p, size)
    item.text = label
    return item


class Layer:
    """Explicitly remove vanished IDs and optional markers between snapshots."""
    def __init__(self):
        self.keys = set()

    def update(self, header, items):
        keys = {(m.ns, m.id) for m in items}
        deletes = [M(header=header, ns=ns, id=i, action=M.DELETE)
                   for ns, i in self.keys-keys]
        self.keys = keys
        return MarkerArray(markers=items+deletes)


def oriented(item, rotation):
    q = item.pose.orientation
    q.x, q.y, q.z, q.w = map(float, rotation.as_quat())
    return item


def axes(header, origin, rotation, name, length):
    for i, color in enumerate((RED, GREEN, BLUE)):
        arrow = marker(header, name, i, M.ARROW, color, size=(.035, .082, .14))
        arrow.points = [point(origin), point(origin+length*rotation.as_matrix()[:, i])]
        yield arrow


def airframe(msg, origin, mount, camera, length=3.):
    local, body = pose_transforms(msg, origin)
    header = Header(frame_id=WORLD, stamp=msg.header.stamp)
    pos = xyz(local.transform.translation)+xyz(body.transform.translation)
    q = body.transform.rotation
    r = Rotation.from_quat([q.x, q.y, q.z, q.w])
    lens = pos+r.apply(mount)
    optical = r*Rotation.from_matrix(OPTICAL.T)
    items = [oriented(marker(header, 'Hull', 0, M.CUBE, WHITE, pos, (.34, .21, .12)), r),
             text(header, 'Vehicle', 0, pos+[0, 0, 1.15], 'X500', WHITE, .42)]
    for i, arm in enumerate(((.18, .18, .06), (.18, -.18, .06),
                             (-.18, .18, .06), (-.18, -.18, .06))):
        rotor = pos+r.apply(arm)
        items.append(line(header, 'Arms', i, [pos, rotor], WHITE, .045))
        items.append(oriented(marker(header, 'Rotors', i, M.CYLINDER,
                                     CYAN if arm[0] > 0 else WHITE, rotor, (.26, .26, .025)), r))
    items.extend(axes(header, pos, r, 'Body FLU', .85))
    items.extend(axes(header, lens, optical, 'Camera optical', .48))
    # Optical corners of the native pinhole image on a short display plane.
    half = np.array([camera.width, camera.height]) * length/(2*camera.focal)
    corners = [lens+optical.apply([x*half[0], y*half[1], length])
               for x, y in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    edges = [p for i, corner in enumerate(corners)
             for p in (lens, corner, corner, corners[(i+1) % 4])]
    items.append(line(header, 'RGB frustum', 0, edges, CYAN, .024, alpha=.85))
    return items


def uncertainty(header, obj, pos, color):
    cov = np.asarray(obj.position_covariance).reshape(3, 3)
    if not np.isfinite(cov).all() or not np.allclose(cov, cov.T):
        return None
    values, basis = np.linalg.eigh(cov)
    if values.min() <= 0:
        return None
    if np.linalg.det(basis) < 0:
        basis[:, 0] *= -1
    # Two standard deviations per semi-axis, hence diameter = 4 sigma.
    return oriented(marker(header, 'Uncertainty', obj.track_id, M.SPHERE, color, pos,
                           4*np.sqrt(values), .27), Rotation.from_matrix(basis))


class Tracks:
    def __init__(self):
        self.history = {}
        self.last = -1

    def render(self, frame):
        h, t = frame.header, stamp(frame)
        if h.frame_id != WORLD:
            raise ValueError('Expected baylands_enu')
        if t < self.last or not frame.enabled or frame.stream_stale:
            self.history.clear()
        self.last = t
        if not frame.enabled or frame.stream_stale:
            return [], []
        items, trails, active = [], [], set()
        for obj in frame.objects:
            i, p = obj.track_id, xyz(obj.position)
            if not i or obj.state not in (obj.MEASURED, obj.PREDICTED) or not np.isfinite(p).all():
                continue
            active.add(i)
            predicted = obj.state == obj.PREDICTED
            color = RED if obj.outlier_rejected else YELLOW if predicted else GREEN
            history = self.history.setdefault(i, deque(maxlen=120))
            if history and (history[-1][2] != obj.label or t-history[-1][0] > 600_000_000):
                history.clear()
            while history and t-history[0][0] > 6_000_000_000:
                history.popleft()
            if not predicted and (not history or history[-1][0] < t):
                history.append((t, p, obj.label))
            if len(history) > 1:
                trails.append(line(h, 'Measured path', i, [s[1] for s in history],
                                   GREEN, .045, True, .8))
            items.append(marker(h, 'Position', i, M.SPHERE, color, p, .105))
            shell = uncertainty(h, obj, p, color)
            if shell is not None:
                items.append(shell)
            # Class symbols and leaders distinguish class without claiming object dimensions.
            top = p+[0, 0, .7]
            items.append(line(h, 'Leaders', i, [p, top], color, .022))
            kind = M.SPHERE if obj.label == 'person' else M.CUBE
            items.append(marker(h, 'Class', i, kind, color, top, .185))
            suffix = ' !' if obj.outlier_rejected else ' ~' if predicted else ''
            items.append(text(h, 'Track IDs', i, p+[0, 0, 1.05],
                              f'#{i} {obj.label}{suffix}', color, .40))
            v = xyz(obj.velocity)
            if obj.velocity_valid and np.isfinite(v).all() and np.linalg.norm(v) >= .15:
                arrow = marker(h, 'Velocity 1s', i, M.ARROW, color, size=(.045, .13, .19))
                arrow.points = [point(p), point(p+v)]
                items.append(arrow)
        self.history = {i: self.history[i] for i in active}
        return items, trails


def references(header, rows):
    """Only called by the independent validator. Errors end at raw measured points."""
    items = []
    for row in rows:
        if not row.get('entity'):
            continue
        i = row['track_id']
        p = np.array([row['truth_'+axis] for axis in 'xyz'])
        items.append(marker(header, 'Surface truth', i, M.SPHERE, BLUE, p, .135))
        if 'error3d_m' in row:
            raw = p+[row['d'+axis+'_m'] for axis in 'xyz']
            items.append(line(header, 'Raw error', i, [p, raw], ORANGE, .045))
            items.append(marker(header, 'Raw endpoint', i, M.CUBE, ORANGE, raw, .055))
            label = f"{row['error3d_m']*100:.1f} cm"
        else:
            label = 'invalid'
        items.append(text(header, 'Surface error', i, p+[0, 0, -.32], label,
                          ORANGE if row['valid'] else RED, .30))
    return items
