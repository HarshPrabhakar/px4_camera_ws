"""Hold a second controller input to follow a road target in PX4 Baylands SITL."""
import argparse
from math import atan2
from pathlib import Path
import signal
import threading
import time

import cv2
import numpy as np
from gz.msgs10.pose_v_pb2 import Pose_V

from .camera import Camera
from .depth import GZ_TOPIC, MODEL, SOURCE
from .detector import FrameRate, annotate
from .follow_math import obstruction, rotation
from .joystick import FollowControls
from .road_lock import ROAD_TARGET, guidance, overlay, select
from .sitl_follow import Sitl, OFFBOARD, POSITION
from .tracking import Tracking

WORLD = '/world/baylands/'
RGB = WORLD + f'model/{MODEL}/link/camera_link/sensor/camera/image'
POSES = WORLD + 'pose/info'
TITLE = 'Baylands | Hold to follow | Q to exit'


def stamp(msg):
    return msg.header.stamp.sec + 1e-9*msg.header.stamp.nsec


class Scene:
    def __init__(self):
        self.latest = None
        self.history = {}

    def receive(self, msg):
        t = stamp(msg)
        drone, targets = None, {}
        for p in msg.pose:
            if p.name != MODEL and not ROAD_TARGET.fullmatch(p.name):
                continue
            pos = np.array([p.position.x, p.position.y, p.position.z])
            if p.name == MODEL:
                drone = pos, rotation(p.orientation)
                continue
            if '_car_' in p.name:
                pos[2] += .95
            last, prev, vel = self.history.get(p.id, (t, pos, np.zeros(2)))
            dt = t-last
            if dt < 0 or dt > .5:
                vel = np.zeros(2)
            elif dt < .12:
                targets[p.name] = p.id, pos, vel
                self.history.setdefault(p.id, (t, pos, vel))
                continue
            else:
                vel = .4*vel + .6*(pos-prev)[:2]/dt
            self.history[p.id] = t, pos, vel
            targets[p.name] = p.id, pos, vel
        if drone is not None:
            self.latest = (time.monotonic(), t, *drone, targets)


class Pilot:
    """Read the joystick independently of camera frames and inference."""
    def __init__(self, px, controls):
        self.px, self.controls = px, controls
        self.enabled = self.pressed = False
        self.lock = self.observation = self.request_time = None
        self.state = 'AI OFF'
        self.error = None
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.run, name='SITL controller')

    def cancel(self, reason):
        self.state = reason
        self.lock = self.request_time = None
        if self.px.requested:
            self.px.relinquish('posctl')

    def step(self, now, enabled, pressed):
        px = self.px
        edge = pressed and not self.pressed and self.enabled
        self.pressed = pressed
        if enabled != self.enabled:
            self.observation = None
        self.enabled = enabled
        if not enabled or not pressed:
            self.cancel('AI OFF' if not enabled else 'Manual')
            return
        if self.lock is None and not edge:
            if self.state in ('AI OFF', 'Manual'):
                self.state = 'Release and press again'
            return
        obs = self.observation
        if obs is None or now-obs[0] > .35:
            self.cancel('No fresh target')
            return
        _, match, pos, rot = obs
        if self.lock is None:
            if px.mode != POSITION or not px.armed or now-px.last > 2.2:
                self.cancel('Arm and fly in Position first')
                return
            self.lock = match.key
            self.start, self.altitude = now, pos[2]
            self.confirmed = False
        if (match.key != self.lock or not px.armed or now-px.last > 2.2
                or not px.proc.exists() or not 1.4 < pos[2] < 5.5):
            self.cancel('Lock or flight checks lost')
            return
        command = guidance(match, pos, rot, self.altitude)
        if command is None:
            self.cancel('Too close')
            return
        if self.request_time is not None and px.mode == OFFBOARD:
            self.confirmed = True
            self.state = 'FOLLOW'
            px.setpoint(*command)
            return
        if px.mode != POSITION or self.confirmed or (
                self.request_time is not None and now-self.request_time > 2.5):
            self.cancel('Offboard unavailable')
            return
        # PX4 requires a sustained stream before accepting Offboard.
        self.state = 'Preparing - keep holding'
        px.setpoint((0., 0.), atan2(rot[1, 0], rot[0, 0]), 0.)
        if now-self.start >= 1.3 and self.request_time is None:
            px.requested = True
            self.request_time = now
            px.mode_request('offboard')

    def run(self):
        try:
            while not self.stop.is_set():
                self.px.read()
                self.step(time.monotonic(), *self.controls.read())
                self.stop.wait(.03)
        except Exception as exc:
            self.error = exc
        finally:
            try:
                self.cancel('Stopped')
            except Exception as exc:
                self.error = exc
            finally:
                self.stop.set()


def observe(image, detections, t, scene, depth, locked):
    if scene is None or depth is None:
        return None, 'Waiting for pose / depth'
    wall, sim, pos, rot, targets = scene
    received, raw = depth
    if (time.monotonic()-min(received, wall) > .35 or
            max(abs(t-sim), abs(t-stamp(raw))) > .18):
        return None, 'Stale pose / depth'
    if (not any(k.key == 'frame_id' and SOURCE in k.value for k in raw.header.data)
            or raw.pixel_format_type != type(raw)(pixel_format_type='R_FLOAT32').pixel_format_type
            or raw.step != 4*raw.width):
        return None, 'Check stereo mount'
    z = np.frombuffer(raw.data, '<f4').reshape(raw.height, raw.width)
    if obstruction(z):
        return None, 'Depth brake'
    match = select(detections, image.shape[1::-1], z, pos, rot, targets, locked)
    if match is None:
        return None, 'Aim at a visible road target'
    return (min(wall, received), match, pos, rot), ''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--switch-axis', type=int, default=7)
    parser.add_argument('--joystick', default='/dev/input/js0')
    parser.add_argument('--device', choices=['auto', 'gpu', 'cpu'], default='auto')
    args = parser.parse_args()
    weights = Path(__file__).resolve().parents[3]/'.models/yolox_s.onnx'
    if not weights.exists():
        raise SystemExit('Missing YOLOX-S. Run scripts/detect.sh first.')
    px = Sitl()
    controls = pilot = camera = sensor = None
    model = Tracking(str(weights), args.device, .5)
    try:
        deadline = time.monotonic()+4
        while not px.last and time.monotonic() < deadline:
            px.read()
            time.sleep(.03)
        if not px.last:
            raise SystemExit('No local PX4 heartbeat. Check SITL instance 0.')
        if px.armed:
            raise SystemExit('Set up controls while disarmed.')
        controls = FollowControls(args.joystick, args.switch_axis)
        camera, sensor = Camera(RGB), Camera(GZ_TOPIC)
        scene = Scene()
        if not camera.transport.subscribe(Pose_V, POSES, scene.receive):
            raise RuntimeError('Missing Baylands poses')
        cv2.namedWindow(TITLE, cv2.WINDOW_NORMAL | cv2.WINDOW_GUI_NORMAL)
        cv2.resizeWindow(TITLE, 800, 600)
        rate = FrameRate()
        pilot = Pilot(px, controls)
        signal.signal(signal.SIGTERM, lambda *_: pilot.stop.set())
        pilot.thread.start()
        depth, active = None, False
        while not pilot.stop.is_set():
            if (cv2.waitKey(1) & 255 in (27, ord('q')) or
                    cv2.getWindowProperty(TITLE, cv2.WND_PROP_VISIBLE) < 1):
                break
            raw = camera.read(.04)
            if raw is None:
                continue
            sample = sensor.read(0)
            if sample is not None:
                depth = time.monotonic(), sample
            t = stamp(raw)
            pixels = np.frombuffer(raw.data, np.uint8).reshape(raw.height, raw.step)
            image = cv2.cvtColor(pixels[:, :raw.width*3].reshape(raw.height, raw.width, 3),
                                 cv2.COLOR_RGB2BGR)
            enabled = pilot.enabled
            if active and not enabled:
                model.pause()
            active = enabled
            detections = model.process(image, t) if enabled else []
            obs, hint = (observe(image, detections, t, scene.latest, depth, pilot.lock)
                         if enabled else (None, ''))
            pilot.observation = obs
            annotate(image, detections, rate.update(time.monotonic()),
                     model.backend if enabled else 'AI OFF', model.hz if enabled else None)
            status = pilot.state if not hint else f'{pilot.state} | {hint}'
            overlay(image, obs[1] if obs else None, status)
            cv2.imshow(TITLE, image)
    finally:
        if pilot:
            pilot.stop.set()
            if pilot.thread.ident is not None:
                pilot.thread.join()
        px.release()
        if controls:
            controls.close()
        if camera:
            camera.transport.unsubscribe(POSES)
            camera.close()
        if sensor:
            sensor.close()
        model.close()
        cv2.destroyAllWindows()
    if pilot.error:
        raise SystemExit(str(pilot.error))


if __name__ == '__main__':
    try:
        main()
    except (RuntimeError, ValueError, OSError) as error:
        raise SystemExit(str(error))
