"""Overlap full-resolution inference and tracking with a single shared frame."""
import multiprocessing as mp
import signal
import time
from collections import deque

import cv2
import numpy as np

from .bytetrack import ByteTracker
from .yolo import Yolo


def infer(pipe, buffer, shape, path, device, threshold):
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    cv2.setNumThreads(4)
    model = Yolo(path, device)
    frame = np.frombuffer(buffer, np.uint8).reshape(shape)
    pipe.send(('ready', model.backend))
    while (stamp := pipe.recv()) is not None:
        boxes = model.detect(frame, min(.1, threshold))
        pipe.send((stamp, model.backend, boxes))


class Tracking:
    def __init__(self, path, device, threshold, person_memory=0.):
        self.options = path, device, threshold
        self.person_memory = person_memory
        if person_memory:
            from .recovery import RecoveryTracker
            self.tracker = RecoveryTracker(threshold, person_memory)
        else:
            self.tracker = ByteTracker(threshold)
        self.worker = None
        self.backend = 'Start'
        self.busy = True
        self.discard_pending = False
        self.pending_header = self.completed = None
        self.results = deque()
        self.last_stamp = None
        self.sent_at = 0.0
        self.submitted = None
        self.hz = 0.0

    def start(self, image):
        ctx = mp.get_context('spawn')
        self.pipe, child = ctx.Pipe()
        buffer = ctx.RawArray('B', image.size)
        self.frame = np.frombuffer(buffer, np.uint8).reshape(image.shape)
        self.worker = ctx.Process(target=infer, args=(child, buffer, image.shape, *self.options))
        self.worker.start()
        child.close()

    def pause(self):
        """Keep the worker warm but discard tracks and any in-flight prediction."""
        self.discard_pending = self.worker is not None and self.busy
        self.tracker.tracks.clear()
        if self.person_memory:
            self.tracker.recovered.clear()
            self.tracker.ambiguous.clear()
            self.tracker.last = None
        self.pending_header = self.completed = None
        self.results.clear()
        self.sent_at = 0.0
        self.submitted = None
        self.hz = 0.0
        self.last_stamp = None

    def process(self, image, stamp, header=None):
        self.completed = None
        if self.worker is None:
            self.start(image)
        if self.frame.shape != image.shape:
            raise RuntimeError('Camera dimensions changed. Restart tracking.')
        if self.last_stamp is not None and stamp < self.last_stamp:
            self.pause()
        self.last_stamp = stamp
        self.collect(stamp)
        if not self.worker.is_alive():
            raise RuntimeError('YOLO worker stopped')
        # Only overwrite shared pixels after the previous inference has completed.
        if not self.busy and (header is None or stamp != self.submitted):
            np.copyto(self.frame, image)
            self.pending_header = header
            self.sent_at = time.monotonic()
            self.submitted = stamp
            self.pipe.send(stamp)
            self.busy = True
        now = time.monotonic()
        while self.results and now - self.results[0] > 2:
            self.results.popleft()
        self.hz = ((len(self.results)-1) / (self.results[-1]-self.results[0])
                   if len(self.results) >= 2 else 0.0)
        return self.tracker.visible(stamp, image.shape[1], image.shape[0])

    def collect(self, stamp):
        """Drain a finished measurement independently of the next camera frame."""
        self.completed = None
        if self.pipe.poll():
            try:
                result = self.pipe.recv()
            except EOFError as exc:
                raise RuntimeError('YOLO worker stopped. Check device and model setup.') from exc
            self.busy = False
            self.backend = result[1]
            if self.discard_pending:
                self.discard_pending = False
            elif result[0] != 'ready' and result[0] <= stamp:
                self.results.append(time.monotonic())
                if self.pending_header is not None and (
                        stamp-result[0] > .35 or time.monotonic()-self.sent_at > .35):
                    return
                if self.person_memory:
                    # The worker finished reading this unannotated exposure.
                    # Do this before process() overwrites the shared frame.
                    self.tracker.update(result[2], result[0], self.frame)
                else:
                    self.tracker.update(result[2], result[0])
                # Only emit measurements at the actual inference time. Keep the
                # nanosecond header rather than converting a float back to ROS time.
                if self.pending_header is not None:
                    tracks = self.tracker.visible(result[0], self.frame.shape[1], self.frame.shape[0])
                    self.completed = self.pending_header, result[2], tracks

    def close(self):
        if self.worker is None:
            return
        try:
            self.pipe.send(None)
        except (BrokenPipeError, OSError):
            pass
        self.worker.join(3)
        if self.worker.is_alive():
            self.worker.terminate()
            self.worker.join()
        self.pipe.close()
