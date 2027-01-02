"""Passive camera and world-coordinate Kalman monitor for the X500."""
from collections import deque
import math
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data as QOS
from PyQt5 import QtWidgets as W
from PyQt5.QtCore import Qt, QRectF, QPointF, QTimer
from PyQt5.QtGui import QColor, QImage, QPainter, QPen, QPolygonF
from sensor_msgs.msg import Image
from px4_camera_interfaces.msg import WorldObjectArray, FilteredObjectArray
from .registration_node import stamp

GREEN, RAW, GOLD, DIM = '#46edb0', '#ff846d', '#ffd265', '#adc1d6'
AXES = ('East', 'North', 'Up')


def xyz(p):
    return (p.x, p.y, p.z)


class Feed:
    def __init__(self):
        self.images, self.raw, self.history = {}, {}, {}
        self.t = self.received = 0
        self.status = 'Waiting for filter'

    def cache(self, table, msg, limit):
        t = stamp(msg)
        if table and t < next(reversed(table)):
            table.clear()
        table[t] = msg
        if len(table) > limit:
            del table[next(iter(table))]

    def filtered(self, msg):
        t = stamp(msg)
        if msg.header.frame_id != 'baylands_enu':
            return
        if msg.stream_stale or not msg.enabled:
            self.history.clear()
            self.status = 'Stream stale' if msg.stream_stale else 'AI off'
            self.t = t
            self.received = time.monotonic()
            return
        if t == self.t:
            return
        if t < self.t or t-self.t > 2_000_000_000:
            self.history.clear()
        self.t, self.received = t, time.monotonic()
        current = {}
        for o in msg.objects:
            if o.state not in (o.MEASURED, o.PREDICTED) or not all(map(math.isfinite, xyz(o.position))):
                continue
            hist = self.history.get(o.track_id, deque(maxlen=320))
            if hist and hist[-1][1].label != o.label:
                hist.clear()
            hist.append((t, o))
            while t-hist[0][0] > 10_000_000_000:
                hist.popleft()
            current[o.track_id] = hist
        self.history = current
        self.status = f'{len(current)} tracks' if current else 'No active tracks'

    def world(self, msg):
        if msg.header.frame_id == 'baylands_enu':
            self.cache(self.raw, msg, 340)

    def samples(self, identity, axis):
        for t, obj in self.history.get(identity, ()):
            frame = self.raw.get(t)
            raw = next((xyz(o.position)[axis] for o in frame.objects
                        if o.valid and o.camera.box.track_id == identity), None) if frame else None
            sigma = math.sqrt(max(0., obj.position_covariance[axis*4]))
            yield (t-self.t)/1e9, raw, xyz(obj.position)[axis], sigma, obj


class Canvas(W.QWidget):
    def __init__(self, window):
        super().__init__()
        self.window = window
        self.hits = []
        self.setMinimumSize(340, 300)

    def mousePressEvent(self, event):
        for rect, identity in self.hits:
            if rect.contains(QPointF(event.pos())):
                self.window.ids.setCurrentIndex(self.window.ids.findData(identity))
                break

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor('#0d1726'))
        w, h = self.width(), self.height()
        if w >= 800:
            camera = QRectF(0, 0, w*.53, h)
            graph = QRectF(w*.53+10, 0, w*.47-10, h)
        else:
            camera = QRectF(0, 0, w, h*.47)
            graph = QRectF(0, h*.47+6, w, h*.53-6)
        self.draw_camera(p, camera)
        self.draw_graph(p, graph)
        p.end()

    def draw_camera(self, p, area):
        self.hits = []
        f = self.window.feed
        key = next((t for t in reversed(f.images) if t <= f.t and t in f.raw
                    and f.t-t < 300000000), None)
        if key is None or self.window.stale:
            p.setPen(QColor(DIM))
            p.drawText(area, Qt.AlignCenter, 'Waiting for matching RGB and world frames')
            return
        msg = f.images[key]
        fmt = {'rgb8': QImage.Format_RGB888, 'bgr8': QImage.Format_BGR888}.get(msg.encoding)
        if fmt is None or msg.step < 3*msg.width or len(msg.data) != msg.step*msg.height:
            return
        img = QImage(memoryview(msg.data), msg.width, msg.height, msg.step, fmt)
        s = min(area.width()/msg.width, area.height()/msg.height)
        target = QRectF(0, 0, msg.width*s, msg.height*s)
        target.moveCenter(area.center())
        p.drawImage(target, img)
        for o in f.raw[key].objects:
            b = o.camera.box
            if b.track_id not in f.history:
                continue
            r = QRectF(target.left()+s*b.left, target.top()+s*b.top,
                       (b.right-b.left)*s, (b.bottom-b.top)*s)
            self.hits.append((r, b.track_id))
            chosen = b.track_id == self.window.ids.currentData()
            color = QColor(GREEN if chosen else '#f0f7ff')
            p.setPen(QPen(color, 3 if chosen else 1))
            p.drawRect(r)
            label = f'#{b.track_id}'
            width = p.fontMetrics().horizontalAdvance(label)+12
            tag = QRectF(min(r.left(), target.right()-width), max(target.top(), r.top()-21), width, 21)
            p.fillRect(tag, color)
            p.setPen(QColor('#071425'))
            p.drawText(tag, Qt.AlignCenter, label)

    def draw_graph(self, p, area):
        a = self.window.axis.currentIndex()
        samples = list(self.window.feed.samples(self.window.ids.currentData(), a))
        p.fillRect(area, QColor('#132336'))
        p.setPen(QColor(DIM))
        if not samples or self.window.stale:
            p.drawText(area, Qt.AlignCenter, 'Waiting for live estimates')
            return
        rect = area.adjusted(72, 39, -18, -34)
        p.drawText(area.adjusted(15, 10, 0, 0), Qt.AlignTop, AXES[a]+'  /  metres')
        ys = [v for _, raw, y, sd, _ in samples for v in (raw, y-2*sd, y+2*sd)
              if v is not None and math.isfinite(v)]
        low, high = min(ys), max(ys)
        pad = max(.04, (high-low)*.1)
        low, high = low-pad, high+pad

        def point(t, y):
            return QPointF(rect.right()+t*rect.width()/10,
                           rect.bottom()-(y-low)*rect.height()/(high-low))

        for i in range(5):
            y = low+(high-low)*i/4
            pos = point(0, y).y()
            p.setPen(QColor('#294157'))
            p.drawLine(point(-10, y), point(0, y))
            p.setPen(QColor(DIM))
            p.drawText(QRectF(area.left(), pos-9, 65, 18), Qt.AlignRight | Qt.AlignVCenter, f'{y:.2f}')
        for t in (-10, -8, -6, -4, -2, 0):
            x = point(t, low).x()
            p.drawText(QRectF(x-18, rect.bottom()+7, 36, 20), Qt.AlignCenter, f'{t}s')
        prev = None
        for t, raw, y, sd, obj in samples:
            color = GOLD if obj.state == obj.PREDICTED else GREEN
            pos = point(t, y)
            if prev and t-prev[0] < .65:
                u, z, sz = prev
                p.setPen(Qt.NoPen)
                p.setBrush(QColor(143, 128, 255, 62))
                p.drawPolygon(QPolygonF([point(u,z-2*sz), point(t,y-2*sd),
                                        point(t,y+2*sd), point(u,z+2*sz)]))
                p.setPen(QPen(QColor(color), 2))
                p.drawLine(point(u,z), pos)
            if raw is not None and math.isfinite(raw):
                p.setPen(Qt.NoPen)
                p.setBrush(QColor(RAW))
                p.drawEllipse(point(t, raw), 2.3, 2.3)
            prev = t, y, sd
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(color))
        p.drawEllipse(pos, 4., 4.)


class Window(W.QWidget):
    def __init__(self, node):
        super().__init__()
        self.setWindowTitle('X500  |  Live Kalman filter')
        self.resize(1080, 552)
        self.setStyleSheet("""QWidget { background:#0d1726; color:#e8f3ff; font:14px 'DejaVu Sans' }
            QComboBox { background:#233d56; padding:6px; border:1px solid #426480; border-radius:4px }""")
        self.feed, self.node, self.stale = Feed(), node, True
        layout = W.QVBoxLayout(self)
        layout.setContentsMargins(14, 12, 14, 12)
        bar = W.QHBoxLayout()
        layout.addLayout(bar)
        self.status = W.QLabel()
        self.ids, self.axis = W.QComboBox(), W.QComboBox()
        self.axis.addItems(AXES)
        for widget in (self.status, self.ids, self.axis):
            bar.addWidget(widget)
        self.canvas = Canvas(self)
        layout.addWidget(self.canvas, 1)
        legend = W.QLabel(f'<font color="{RAW}">● Raw</font>　<font color="{GREEN}">━ Filtered</font>　'
                          f'<font color="{GOLD}">━ Predicted</font>　<font color="#b5a6ff">■ ±2σ</font>')
        legend.setWordWrap(True)
        layout.addWidget(legend)
        self.stats = W.QLabel()
        self.stats.setWordWrap(True)
        layout.addWidget(self.stats)
        node.create_subscription(Image, '/camera/image_raw',
                                 lambda m: self.feed.cache(self.feed.images, m, 12), QOS)
        node.create_subscription(WorldObjectArray, '/localization/objects/world', self.feed.world, QOS)
        node.create_subscription(FilteredObjectArray, '/localization/objects/filtered', self.feed.filtered, QOS)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(40)
        self.logged = False

    def tick(self):
        if not rclpy.ok():
            self.close()
            return
        for _ in range(12):
            rclpy.spin_once(self.node, timeout_sec=0.)
        f = self.feed
        self.stale = time.monotonic()-f.received > 2
        ids = [] if self.stale else sorted(f.history)
        old = self.ids.currentData()
        if ids != [self.ids.itemData(i) for i in range(self.ids.count())]:
            self.ids.clear()
            for i in ids:
                self.ids.addItem(f'#{i}  {f.history[i][-1][1].label}', i)
            if old in ids:
                self.ids.setCurrentIndex(ids.index(old))
        state = 'Waiting for filter' if self.stale else f.status
        self.status.setText(f'<b style="color:#64dcff">KALMAN</b>　{state}')
        values = list(f.samples(self.ids.currentData(), self.axis.currentIndex()))
        if values:
            _, raw, y, sd, obj = values[-1]
            mode = 'PREDICTED' if obj.state == obj.PREDICTED else 'MEASURED'
            if obj.outlier_rejected:
                mode = 'REJECTED'
            speed = f'{obj.speed_mps:.2f} m/s' if obj.velocity_valid else '—'
            z = f'{raw:.3f}' if raw is not None else '—'
            self.stats.setText(f'{mode}　 Raw {z} m　 Filtered {y:.3f} m　 σ {sd:.3f} m　 Speed {speed}　 '
                               f'Age {obj.measurement_age_ms:.0f} ms')
            if not self.logged and raw is not None and self.canvas.hits and len(values) > 5:
                print('Live RGB and Kalman data:', self.ids.currentText(), self.stats.text(), flush=True)
                self.logged = True
        else:
            self.stats.setText('Start the geolocation pipeline and keep a tracked object in view.')
        self.canvas.update()


def main():
    app = W.QApplication([])
    rclpy.init()
    node = rclpy.create_node('x500_kalman_monitor')
    window = Window(node)
    window.show()
    try:
        app.exec_()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
