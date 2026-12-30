"""Local-only PX4 SITL setpoints. No remote endpoint, arming or takeoff API."""
import math
import os
from pathlib import Path
import re
import site
import socket
import subprocess
import sys
import time

# PX4's existing pymavlink install is in the user site. Keep ROS/NumPy first.
sys.path.append(site.getusersitepackages())
try:
    from pymavlink.dialects.v20 import common as mav
finally:
    sys.path.pop()

HOLD = 4 + (3 << 8)
ORBIT = 3 + (1 << 8)
POSITION = 3
OFFBOARD = 6
BIN = Path(os.getenv('PX4_DIR', Path.home() / 'src/PX4-Autopilot')) / 'build/px4_sitl_default/bin'


class Sitl:
    def __init__(self, instance=0):
        self.instance = instance
        self.system = instance + 1
        self.port = 14580 + instance
        entry = subprocess.check_output(['ss', '-H', '-ulnp', 'sport', '=', f':{self.port}'], text=True)
        match = re.search(r'"px4",pid=(\d+)', entry)
        if not match or len(entry.splitlines()) != 1:
            raise RuntimeError('Cannot verify a local PX4 SITL offboard endpoint')
        self.proc = Path('/proc') / match[1]
        if (self.proc/'exe').resolve() != (BIN/'px4').resolve():
            raise RuntimeError('Only the workspace PX4 SITL build is supported')
        env = dict(item.split(b'=', 1) for item in (self.proc/'environ').read_bytes().split(b'\0') if b'=' in item)
        if env.get(b'GZ_PARTITION', b'') != os.environ.get('GZ_PARTITION', '').encode():
            raise RuntimeError('Gazebo partition and PX4 instance differ')
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1', 14540 + instance))
        self.sock.connect(('127.0.0.1', self.port))
        self.sock.setblocking(False)
        self.link = mav.MAVLink(self.sock.makefile('wb', buffering=0), srcSystem=245, srcComponent=191)
        self.link.robust_parsing = True
        self.mode = None
        self.last = 0
        self.armed = False
        self.requested = False

    def read(self):
        while True:
            try:
                data = self.sock.recv(65535)
            except BlockingIOError:
                break
            for packet in self.link.parse_buffer(data) or ():
                if (packet.get_type() == 'HEARTBEAT' and packet.get_srcSystem() == self.system
                        and packet.get_srcComponent() == 1 and packet.autopilot == mav.MAV_AUTOPILOT_PX4):
                    self.last = time.monotonic()
                    self.mode = packet.custom_mode >> 16
                    self.armed = bool(packet.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)

    def mode_request(self, mode):
        if mode not in ('offboard', 'auto:loiter', 'posctl') or not self.proc.exists():
            raise RuntimeError('SITL session unavailable')
        subprocess.run([BIN/'px4-commander', '--instance', str(self.instance), 'mode', mode],
                       check=True, timeout=2)

    def check(self):
        self.read()
        if not self.proc.exists() or time.monotonic()-self.last > 2.2 or not self.armed:
            raise RuntimeError('Stale heartbeat or disarmed SITL. Start after QGC takeoff.')

    def setpoint(self, velocity, yaw, climb):
        # Position and acceleration ignored. ENU (east,north,up) -> NED.
        mask = 7 | (7 << 6) | (1 << 11)
        self.link.set_position_target_local_ned_send(
            0, self.system, 1, mav.MAV_FRAME_LOCAL_NED, mask, 0, 0, 0,
            velocity[1], velocity[0], -climb, 0, 0, 0,
            math.remainder(math.pi/2-yaw, 2*math.pi), 0)

    def settle(self):
        self.check()
        if self.mode not in (HOLD, ORBIT):
            raise RuntimeError('Use QGroundControl Hold or Orbit before following')
        if self.mode != HOLD:
            self.mode_request('auto:loiter')
            # Let the moving X500 brake before picking the spawn location.
            deadline = time.monotonic() + 3
            while time.monotonic() < deadline:
                self.check()
                if self.mode not in (HOLD, ORBIT):
                    raise RuntimeError('Mode changed during transition')
                time.sleep(.05)
            if self.mode != HOLD:
                raise RuntimeError('Hold not confirmed')

    def engage(self, yaw):
        deadline = time.monotonic()+1.8
        while time.monotonic() < deadline:
            self.check()
            if self.mode != HOLD:
                raise RuntimeError('Hold not confirmed')
            self.setpoint((0, 0), yaw, 0)
            time.sleep(.04)
        self.requested = True
        self.mode_request('offboard')
        deadline = time.monotonic()+2.5
        while time.monotonic() < deadline:
            self.check()
            if self.mode == OFFBOARD:
                return
            if self.mode != HOLD:
                break
            self.setpoint((0, 0), yaw, 0)
            time.sleep(.04)
        raise RuntimeError('Offboard not confirmed')

    def relinquish(self, mode='auto:loiter'):
        """Return only our own Offboard session, respecting pilot mode changes."""
        if self.requested and self.proc.exists():
            self.read()
            status = subprocess.check_output(
                [BIN/'px4-commander', '--instance', str(self.instance), 'status'],
                text=True, timeout=2)
            # Ignore the separate "user intended navigation mode" status line.
            if any(line.endswith('] navigation mode: Offboard') for line in status.splitlines()):
                self.mode_request(mode)
        self.requested = False

    def release(self):
        try:
            self.relinquish()
        finally:
            self.link.file.close()
            self.sock.close()
