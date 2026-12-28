"""Display timestamp-matched images from the live Baylands stereo X500."""
import argparse
from collections import deque
from pathlib import Path
from threading import Lock
import time

import cv2
import numpy as np
from gz.msgs10.image_pb2 import Image
from gz.transport13 import Node

TITLE = 'Stereo X500 | Baylands'
VIEWS = ('rgb', 'depth', 'left', 'right')
LABELS = ('RGB', 'Simulated depth', 'Left stereo', 'Right stereo')
FORMATS = ('RGB_INT8', 'R_FLOAT32', 'L_INT8', 'L_INT8')
NEAR, FAR = .3, 20.
BG = (24, 19, 15)
WHITE = (247, 244, 237)
MUTED = (197, 178, 157)
ACCENT = (199, 226, 88)


class Frames:
    """Keep a bounded history for delivery jitter and take the newest complete set."""
    def __init__(self):
        self.pending = {}
        self.lock = Lock()
        self.last = -1

    def receive(self, key, msg):
        stamp = msg.header.stamp
        t = stamp.sec * 1_000_000_000 + stamp.nsec
        with self.lock:
            if t <= self.last:
                return
            self.pending.setdefault(t, {})[key] = msg
            if len(self.pending) > 6:
                del self.pending[min(self.pending)]

    def take(self):
        with self.lock:
            t = max((k for k, v in self.pending.items() if len(v) == 4), default=None)
            if t is None:
                return None
            self.last = t
            result = self.pending[t]
            self.pending = {k: v for k, v in self.pending.items() if k > t}
            return result


def color_depth(depth):
    # Log spacing preserves contrast on the foreground near a landed vehicle.
    valid = np.isfinite(depth) & (depth >= NEAR) & (depth <= FAR)
    safe = np.where(valid, depth, FAR)
    level = np.log(safe / NEAR) / np.log(FAR / NEAR)
    pixels = np.rint(255 * (1 - np.clip(level, 0, 1))).astype(np.uint8)
    result = cv2.applyColorMap(pixels, cv2.COLORMAP_TURBO)
    result[~valid] = 0
    return result


def decode(key, msg):
    enum = msg.DESCRIPTOR.fields_by_name['pixel_format_type'].enum_type
    fmt = enum.values_by_number[msg.pixel_format_type].name
    if fmt != FORMATS[VIEWS.index(key)]:
        raise ValueError(f'Unexpected {key} format {fmt}')
    rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    if key == 'depth':
        return color_depth(rows[:, :msg.width * 4].view('<f4'))
    if key == 'rgb':
        rgb = rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    return cv2.cvtColor(rows[:, :msg.width], cv2.COLOR_GRAY2BGR)


def text(canvas, value, x, y, scale=.56, color=WHITE):
    cv2.putText(canvas, value, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale,
                color, 1, cv2.LINE_AA)


def legend(canvas, x, y, width):
    ramp = np.geomspace(NEAR, FAR, width, dtype=np.float32)[None, :]
    canvas[y:y+9, x:x+width] = color_depth(ramp)
    for d in (NEAR, 1, 3, 10, FAR):
        offset = round((width - 1) * np.log(d / NEAR) / np.log(FAR / NEAR))
        text(canvas, f'{d:g} m', x + offset - 14, y + 29, .45, MUTED)


def render(batch, name, fps, selected=0):
    canvas = np.full((842, 1200, 3), BG, np.uint8)
    text(canvas, 'X500  /  BAYLANDS', 18, 32, .7, ACCENT)
    text(canvas, name, 284, 32, .61)
    text(canvas, f'{fps:4.1f} FPS   |   Synchronized', 908, 32, .56, ACCENT)
    for i, key in enumerate(VIEWS):
        if selected and selected != i + 1:
            continue
        x, y, w, h = (16, 50, 1168, 740) if selected else (
            16 + (i % 2) * 590, 50 + (i // 2) * 376, 578, 368)
        msg = batch[key]
        text(canvas, f'{i+1}   {LABELS[i]}', x+6, y+22, .6)
        text(canvas, f'{msg.width} x {msg.height}', x+w-116, y+22, .49, MUTED)
        image = decode(key, msg)
        scale = min(w / msg.width, (h-32) / msg.height)
        iw, ih = round(msg.width * scale), round(msg.height * scale)
        left, top = x + (w-iw)//2, y + 32 + (h-32-ih)//2
        canvas[top:top+ih, left:left+iw] = cv2.resize(image, (iw, ih))
    text(canvas, '0  Grid     1-4  Focus     Q  Quit', 17, 821, .54)
    text(canvas, 'Black = no depth', 410, 821, .53, MUTED)
    legend(canvas, 638, 800, 515)
    return canvas


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model-file', type=Path, required=True)
    args = parser.parse_args()
    if not args.model_file.is_file():
        parser.error('Start the stereo vehicle with /usr/bin/python3 scripts/stereo.py start')
    name = args.model_file.read_text().strip()
    topics = {key: f'/d435/{key}/image' for key in ('left', 'right', 'depth')}
    topics['rgb'] = f'/world/baylands/model/{name}/link/camera_link/sensor/camera/image'
    cv2.setNumThreads(2)
    frames = Frames()
    node = Node()
    subscribed = []
    try:
        for key, topic in topics.items():
            if not node.subscribe(Image, topic, lambda m, k=key: frames.receive(k, m)):
                raise RuntimeError(f'Cannot subscribe to {topic}')
            subscribed.append(topic)
        cv2.namedWindow(TITLE, cv2.WINDOW_NORMAL | cv2.WINDOW_GUI_NORMAL)
        cv2.resizeWindow(TITLE, 960, 674)
        selected = 0
        times = deque(maxlen=31)
        last = time.monotonic()
        waiting = False
        while True:
            batch = frames.take()
            now = time.monotonic()
            if batch:
                waiting = False
                last = now
                times.append(now)
                fps = (len(times)-1)/(now-times[0]) if len(times) > 1 else 0
                cv2.imshow(TITLE, render(batch, name, fps, selected))
            elif not waiting and (not times or now-last > 2):
                waiting = True
                times.clear()
                panel = np.full((842, 1200, 3), BG, np.uint8)
                text(panel, f'Waiting for synchronized frames from {name}', 60, 393, .85)
                text(panel, 'Check Baylands is playing and run scripts/stereo.py status.    Q  Quit',
                     60, 445, .65, MUTED)
                cv2.imshow(TITLE, panel)
            key = cv2.waitKey(1 if batch else 5) & 255
            if key in (27, ord('q'), ord('Q')) or cv2.getWindowProperty(TITLE, cv2.WND_PROP_VISIBLE) < 1:
                break
            if ord('0') <= key <= ord('4'):
                selected = key - ord('0')
    except KeyboardInterrupt:
        pass
    finally:
        for topic in subscribed:
            node.unsubscribe(topic)
        cv2.destroyAllWindows()
        del node
        time.sleep(.5)


if __name__ == '__main__':
    main()
