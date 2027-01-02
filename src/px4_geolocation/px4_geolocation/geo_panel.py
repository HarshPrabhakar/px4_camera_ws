"""Optional scrollable monitor for matched geographic and filtered measurements."""
from collections import OrderedDict
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data as QOS
from PyQt5 import QtCore, QtGui, QtWidgets as Qt
from px4_camera_interfaces.msg import FilteredObjectArray, GeographicObjectArray
from .registration_node import stamp

COLUMNS = ('Track', 'State', 'East m', 'North m', 'Up m', 'm/s', 'Course',
           'σ East m', 'Latitude °', 'Longitude °', 'Height m')
GREEN, YELLOW, RED = '#56efb3', '#ffd46b', '#ff797e'


def rows(frame, geo):
    fixes = {}
    if geo and geo.simulated and geo.enabled and geo.header == frame.header:
        fixes = {g.track_id: g for g in geo.objects}
    visible = set()
    for o in sorted(frame.objects, key=lambda x: x.track_id):
        if o.state not in (o.MEASURED, o.PREDICTED):
            continue
        visible.add(o.track_id)
        g = fixes.get(o.track_id)
        state, color = ('Measured', GREEN) if o.state == o.MEASURED else ('Predicted', YELLOW)
        if o.outlier_rejected:
            state, color = 'Rejected', RED
        p = o.position
        values = [f'#{o.track_id}  {o.label}', state, f'{p.x:.2f}', f'{p.y:.2f}', f'{p.z:.2f}',
                  f'{o.speed_mps:.2f}' if o.velocity_valid else '—',
                  f'{o.heading_deg:.0f}°' if o.heading_valid else '—',
                  f'{max(0., o.position_covariance[0])**.5:.3f}']
        if g and g.valid and o.state == o.MEASURED:
            values += [f'{g.latitude_deg:.7f}', f'{g.longitude_deg:.7f}', f'{g.altitude_ellipsoid_m:.2f}']
        else:
            values += ['—']*3
        yield values, color
    for i, g in fixes.items():
        if i not in visible and not g.valid:
            yield [f'#{i}  {g.label}', 'Invalid'] + ['—']*(len(COLUMNS)-2), RED


class Panel(Qt.QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.latest, self.geo = None, OrderedDict()
        self.received = 0.
        self.setWindowTitle('X500  |  Geographic monitor')
        self.resize(1080, 415)
        self.setMinimumSize(380, 195)
        layout = Qt.QVBoxLayout(self)
        layout.setContentsMargins(16, 14, 16, 12)
        layout.setSpacing(10)
        self.status = Qt.QLabel()
        self.status.setWordWrap(True)
        layout.addWidget(self.status)
        self.table = Qt.QTableWidget(0, len(COLUMNS))
        self.table.setHorizontalHeaderLabels(COLUMNS)
        self.table.horizontalHeader().setSectionResizeMode(Qt.QHeaderView.ResizeToContents)
        self.table.horizontalHeader().setMinimumSectionSize(62)
        self.table.verticalHeader().hide()
        self.table.verticalHeader().setDefaultSectionSize(33)
        self.table.setEditTriggers(Qt.QAbstractItemView.NoEditTriggers)
        self.table.setHorizontalScrollMode(Qt.QAbstractItemView.ScrollPerPixel)
        self.table.setSelectionBehavior(Qt.QAbstractItemView.SelectRows)
        self.table.setShowGrid(False)
        self.table.setAlternatingRowColors(True)
        layout.addWidget(self.table)
        note = Qt.QLabel('Filtered ENU  ·  Raw simulated WGS84 at the same exposure  ·  '
                         'Ellipsoidal height  ·  Course clockwise from north')
        note.setWordWrap(True)
        layout.addWidget(note)
        self.setStyleSheet("""
            QWidget {background:#101c2c; color:#b2c9de; font: 13px 'DejaVu Sans'}
            QTableWidget {background:#16263a; alternate-background-color:#1c3046;
                color:#ecf5ff; border:none; selection-background-color:#345773}
            QHeaderView::section {background:#223d57; color:#cfe7ff; padding:9px; border:none}
            QTableWidget::item {padding:6px}
            QScrollBar::handle {background:#527493; min-width:25px; min-height:25px}
        """)
        node.create_subscription(FilteredObjectArray, '/localization/objects/filtered', self.tracks, QOS)
        node.create_subscription(GeographicObjectArray, '/localization/objects/geographic', self.fix, QOS)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(60)

    def tracks(self, msg):
        if self.latest and stamp(msg) < stamp(self.latest):
            self.geo.clear()
        self.latest, self.received = msg, time.monotonic()

    def fix(self, msg):
        self.geo[stamp(msg)] = msg
        if len(self.geo) > 24:
            self.geo.popitem(last=False)

    def tick(self):
        if not rclpy.ok():
            self.close()
            return
        for _ in range(8):
            rclpy.spin_once(self.node, timeout_sec=0.)
        frame = self.latest
        data = []
        if not frame or frame.stream_stale or time.monotonic()-self.received > 2:
            title = 'Waiting for filtered positions'
        elif not frame.enabled:
            title = 'AI off'
        else:
            geo = self.geo.get(stamp(frame))
            data = list(rows(frame, geo))
            title = f'{len(data)} tracks  ·  {stamp(frame)/1e9:.3f} s'
            if geo is None:
                title += '  ·  Waiting for matching geographic data'
        self.status.setText('<b style="font-size:17px;color:#62defa">X500 &nbsp; / &nbsp; BAYLANDS</b>'
                            ' &nbsp; &nbsp; SIMULATION &nbsp; · &nbsp; '+title)
        self.table.setRowCount(len(data))
        for i, (values, color) in enumerate(data):
            for j, value in enumerate(values):
                item = Qt.QTableWidgetItem(value)
                if j < 2:
                    item.setForeground(QtGui.QColor(color))
                else:
                    item.setTextAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
                self.table.setItem(i, j, item)


def main():
    app = Qt.QApplication([])
    rclpy.init()
    node = rclpy.create_node('x500_geo_panel')
    panel = Panel(node)
    panel.show()
    try:
        app.exec_()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
