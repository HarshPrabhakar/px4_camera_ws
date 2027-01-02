"""Session-only visual association for measured person boxes. No flight inputs."""
import math

import cv2
import numpy as np
from scipy.optimize import linear_sum_assignment

from .bytetrack import ByteTracker, associate, overlap


def appearance(image, box):
    """Two small H/S histograms, with a separate brightness bin for grey pixels."""
    if image is None:
        return None
    l, t, r, b = box
    w, h = r-l, b-t
    patch = image[max(0, t+h//5):min(len(image), b-h//6),
                  max(0, l+w//4):min(image.shape[1], r-w//4)]
    if patch.shape[0] < 8 or patch.shape[1] < 4:
        return None
    hsv = cv2.cvtColor(cv2.resize(patch, (12, 24), interpolation=cv2.INTER_AREA),
                       cv2.COLOR_BGR2HSV)
    hue, sat, value = cv2.split(hsv)
    bins = np.where((sat < 42) | (value < 35), 12 + value//64, hue//15)
    return np.concatenate([np.bincount(part.ravel(), minlength=16)
                           for part in np.split(bins, 2)]).astype('f') / bins.size


class RecoveryTracker(ByteTracker):
    """Preserve ordinary vehicle matching and add conservative person recovery."""
    def __init__(self, threshold=.5, seconds=2.5):
        super().__init__(threshold)
        if not .35 <= seconds <= 5:
            raise ValueError('Person memory must be 0.35–5 seconds')
        self.seconds = seconds
        self.ambiguous = set()
        self.recovered = set()

    def lifetime(self, track):
        return self.seconds if track.label == 'person' else self.buffer

    def update(self, detections, now, image=None):
        self.ambiguous.clear()
        self.recovered.clear()
        self.features = {id(d): appearance(image, d[2]) for d in detections
                         if d[0] == 'person' and d[1] >= self.threshold}
        super().update(detections, now)
        lost = []
        for track in self.tracks:
            if track.label != 'person':
                continue
            if track.lost:
                lost.append(track)
            elif track.seen == now:
                feature = self.features.get(id(track.observation))
                if feature is not None:
                    track.samples = getattr(track, 'samples', 0) + 1
                    track.feature = feature
        # Bound inactive hypotheses independently of the number of live objects.
        expired = set(sorted(lost, key=lambda t: t.seen, reverse=True)[32:])
        self.tracks = [t for t in self.tracks if t not in expired]
        self.features.clear()

    def affinity(self, track, detection, now):
        _, score, box = detection
        pred = track.box(now)
        iou = overlap(pred, box)
        gap = now-track.seen
        returning = track.lost or gap > .35
        a = getattr(track, 'feature', None)
        b = self.features.get(id(detection))
        similarity = None if a is None or b is None else float(np.minimum(a, b).sum())
        if not returning:
            if iou*score < .2:
                return 0.
            return iou*score if similarity is None else .6*iou*score + .4*similarity
        if similarity is None or similarity < .72 or score < max(.55, self.threshold):
            return 0.
        if gap > .35 and getattr(track, 'samples', 0) < 3:
            return 0.
        w, h = pred[2]-pred[0], pred[3]-pred[1]
        if not (.65 <= (box[2]-box[0])/w <= 1.55 and .75 <= (box[3]-box[1])/h <= 1.35):
            return 0.
        dx = (box[0]+box[2]-pred[0]-pred[2])/2
        dy = (box[1]+box[3]-pred[1]-pred[3])/2
        drift = math.hypot(dx, dy)/h
        if drift > min(.65, .25+.25*gap) or (iou < .2 and similarity < .88):
            return 0.
        return .55*similarity + .25*(1-drift) + .2*score

    def match_strong(self, active, strong, now):
        other, new = associate([t for t in active if t.label != 'person'],
                               [d for d in strong if d[0] != 'person'], now, .2, True)
        people = [t for t in active if t.label == 'person']
        boxes = [d for d in strong if d[0] == 'person']
        scores = np.zeros((len(people), len(boxes)))
        for i, track in enumerate(people):
            for j, detection in enumerate(boxes):
                scores[i, j] = self.affinity(track, detection, now)
        # An assignment must be unique in both directions. Withhold contested
        # detections from both the weak pass and new-ID creation for this frame.
        rows, cols = set(), set()
        for matrix, own, opposite in ((scores, rows, cols), (scores.T, cols, rows)):
            for i, row in enumerate(matrix):
                if np.any(row):
                    near = np.flatnonzero((row > 0) & (row >= row.max()-.10))
                    if len(near) > 1:
                        own.add(i)
                        opposite.update(near)
        for i in rows:
            people[i].lost = True
            self.ambiguous.add(people[i].identity)
            scores[i, :] = 0
        for j in cols:
            scores[:, j] = 0
        used = set()
        for i, j in zip(*linear_sum_assignment(-scores)):
            if scores[i, j] <= 0:
                continue
            track = people[i]
            if track.lost or now-track.seen > .35:
                self.recovered.add(track.identity)
            track.correct(boxes[j], now)
            used.add(i)
            cols.add(j)
        for i, track in enumerate(people):
            if i not in used:
                if now-track.seen > .35:
                    track.lost = True
                other.append(track)
        return other, new + [d for j, d in enumerate(boxes) if j not in cols]
