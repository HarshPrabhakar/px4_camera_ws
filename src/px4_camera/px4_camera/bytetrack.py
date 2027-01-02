"""ByteTrack adaptation for timestamped person and vehicle detections.

See Zhang et al., https://arxiv.org/abs/2110.06864. Association runs at
detector timestamps. Rendering extrapolates without advancing filter state.
"""
import cv2
import numpy as np
from scipy.optimize import linear_sum_assignment


def measurement(box):
    x, y, right, bottom = box
    return np.array([(x + right) / 2, (y + bottom) / 2, right - x, bottom - y],
                    dtype=np.float32).reshape(4, 1)


def overlap(a, b):
    x, y, r, d = a
    u, v, s, t = b
    common = max(0, min(r, s) - max(x, u)) * max(0, min(d, t) - max(y, v))
    return common / max(1, (r - x) * (d - y) + (s - u) * (t - v) - common)


class Track:
    def __init__(self, identity, detection, now, confirmed):
        self.confirmed = confirmed
        self.identity = identity
        self.observation = detection
        self.label, self.score, box = detection
        self.seen = self.time = now
        self.lost = False
        # Centre, dimensions and their velocities in pixels per second.
        self.kf = cv2.KalmanFilter(8, 4)
        self.kf.measurementMatrix = np.eye(4, 8, dtype=np.float32)
        self.kf.statePost = np.vstack((measurement(box), np.zeros((4, 1), np.float32)))
        self.kf.errorCovPost = np.diag([25, 25, 16, 16, 40000, 40000, 400, 400]).astype('f')
        self.kf.measurementNoiseCov = np.diag([9, 9, 16, 16]).astype('f')

    def predict(self, now):
        dt = now - self.time
        transition = np.eye(8, dtype=np.float32)
        transition[:4, 4:] = np.eye(4) * dt
        self.kf.transitionMatrix = transition
        self.kf.processNoiseCov = np.diag([100, 100, 25, 25, 8000, 8000, 100, 100]).astype('f') * dt
        self.kf.predict()
        self.time = now

    def correct(self, detection, now):
        self.observation = detection
        self.label, self.score, box = detection
        self.kf.correct(measurement(box))
        self.confirmed = True
        self.seen = now
        self.lost = False

    def box(self, now):
        state = self.kf.statePost.ravel()
        x, y, w, h = state[:4] + max(0, now - self.time) * state[4:]
        w, h = max(1, w), max(1, h)
        return (round(x-w/2), round(y-h/2), round(x+w/2), round(y+h/2))


def associate(tracks, detections, now, minimum, fuse):
    """Gate by category and IoU before global assignment. Return leftovers."""
    cost = np.full((len(tracks), len(detections)), 1e4)
    for i, track in enumerate(tracks):
        predicted = track.box(now)
        for j, (label, score, box) in enumerate(detections):
            # The same pickup can alternate between COCO car and truck.
            if (label == 'person') != (track.label == 'person'):
                continue
            affinity = overlap(predicted, box) * (score if fuse else 1)
            if affinity >= minimum:
                cost[i, j] = 1 - affinity
    used_tracks, used_boxes = set(), set()
    for i, j in zip(*linear_sum_assignment(cost)):
        if cost[i, j] < 1:
            tracks[i].correct(detections[j], now)
            used_tracks.add(i)
            used_boxes.add(j)
    return ([t for i, t in enumerate(tracks) if i not in used_tracks],
            [d for j, d in enumerate(detections) if j not in used_boxes])


class ByteTracker:
    def __init__(self, threshold=.5, buffer_seconds=1.0):
        self.threshold = threshold
        self.buffer = buffer_seconds
        self.tracks = []
        self.next_id = 1
        self.last = None

    def match_strong(self, active, strong, now):
        return associate(active, strong, now, .2, True)

    def lifetime(self, track):
        return self.buffer

    def update(self, detections, now):
        first = self.last is None or now < self.last
        if first:
            self.tracks.clear()
        self.last = now
        self.tracks = [t for t in self.tracks if now - t.seen <= self.lifetime(t)]
        for track in self.tracks:
            track.predict(now)
        strong = [d for d in detections if d[1] >= self.threshold]
        weak = [d for d in detections if .1 <= d[1] < self.threshold]
        active = [t for t in self.tracks if t.confirmed]
        tentative = [t for t in self.tracks if not t.confirmed]
        unmatched, new = self.match_strong(active, strong, now)
        # Weak boxes can rescue an active ID, never create or revive one.
        missing, _ = associate([t for t in unmatched if not t.lost], weak, now, .5, False)
        for track in missing:
            track.lost = True
        # Confirm new arrivals on a second strong observation or discard them.
        _, new = associate(tentative, new, now, .3, True)
        self.tracks = [t for t in self.tracks if t.confirmed]
        for detection in new:
            self.tracks.append(Track(self.next_id, detection, now, first))
            self.next_id += 1

    def visible(self, now, width, height):
        result = []
        for t in self.tracks:
            if not t.confirmed or t.lost or not 0 <= now - t.seen <= .35:
                continue
            x, y, r, b = t.box(now)
            box = (max(x, 0), max(y, 0), min(r, width), min(b, height))
            if box[2] > box[0] and box[3] > box[1]:
                result.append((t.label, t.score, box, t.identity))
        return result
