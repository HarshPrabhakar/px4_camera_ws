"""Keyboard-driven Gazebo target with PX4 SITL camera following."""
import argparse
import math
import signal
import time
import tkinter as tk

import cv2
import numpy as np
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.image_pb2 import Image
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.scene_pb2 import Scene
from gz.transport13 import Node

from .depth import GZ_TOPIC, MODEL, SOURCE
from .follow_math import (GROUND, DEPTH_ORIGIN, RGB_ORIGIN, MIN_GAP, clear, depth_range,
                          guidance, motion, obstruction, project, rotation, spawn_point)
from .sitl_follow import Sitl, OFFBOARD

WORLD = '/world/baylands/'
RGB = WORLD + f'model/{MODEL}/link/camera_link/sensor/camera/image'
POSES = WORLD + 'dynamic_pose/info'
TARGET = 'wasd_target'
ASSETS = {'person': ('standing%20person', .45, 1.0), 'vehicle': ('hatchback', 2.5, .75)}


def pose_for(point, heading):
    msg = Pose(name=TARGET)
    msg.position.x, msg.position.y = point
    msg.position.z = GROUND
    msg.orientation.w = math.cos(heading/2)
    msg.orientation.z = math.sin(heading/2)
    return msg


class Session:
    def __init__(self, kind, instance=0):
        self.kind = kind
        self.asset, self.radius, self.height = ASSETS[kind]
        self.target_id = None
        self.active = False
        self.frames = {}
        self.node = Node()
        self.px = Sitl(instance)
        self.topics = []
        self.state = 'Press F to start following'
        self.distance = None
        self.surface = None

    def request(self, action, msg, response=Boolean, timeout=3000):
        ok, result = self.node.request(WORLD+action, msg, type(msg), response, timeout)
        if not ok or (response is Boolean and not result.data):
            raise RuntimeError(f'Gazebo {action} failed. Check Baylands is playing.')
        return result

    def connect(self):
        def poses(msg):
            for pose in msg.pose:
                if pose.name == MODEL:
                    p = pose.position
                    self.frames['pose'] = (time.monotonic(), np.array([p.x, p.y, p.z]),
                                           rotation(pose.orientation))
                    break

        def depth(msg):
            if any(f.key == 'frame_id' and SOURCE in f.value for f in msg.header.data):
                self.frames['depth'] = (time.monotonic(), msg)

        def rgb(msg):
            self.frames['rgb'] = (time.monotonic(), msg)

        for topic, typ, fn in [(POSES, Pose_V, poses), (GZ_TOPIC, Image, depth), (RGB, Image, rgb)]:
            if not self.node.subscribe(typ, topic, fn):
                raise RuntimeError('Cannot subscribe to ' + topic)
            self.topics.append(topic)
        self.obstacles = []
        for m in self.request('scene/info', Empty(), Scene).model:
            if m.name == TARGET:
                raise RuntimeError('A WASD target already exists. Close the other session first.')
            if m.name.startswith(('field_car_', 'field_person_')):
                self.obstacles.append((np.array([m.pose.position.x, m.pose.position.y]),
                                       2.6 if 'car' in m.name else .45))
        deadline = time.monotonic()+8
        while time.monotonic()<deadline:
            self.px.read()
            if len(self.frames) == 3 and self.px.last:
                return
            time.sleep(.03)
        raise RuntimeError('Missing SITL heartbeat, camera, pose or depth. Check ./scripts/depth.sh')

    def inputs(self):
        now = time.monotonic()
        if any(now-data[0] > .6 for data in self.frames.values()):
            raise RuntimeError('Stale camera, pose or depth')
        _, self.pos, self.rot = self.frames['pose']
        self.cam = self.pos + self.rot @ DEPTH_ORIGIN
        self.yaw = math.atan2(self.rot[1, 0], self.rot[0, 0])
        if not 1.35 < self.pos[2] < 3.6 or not clear(self.cam[:2], [], .9):
            raise RuntimeError('Use QGC to hover about 2.5 m above the Baylands launch field')
        msg = self.frames['depth'][1]
        if msg.step != msg.width*4 or msg.pixel_format_type != Image(pixel_format_type='R_FLOAT32').pixel_format_type:
            raise RuntimeError('Unexpected depth format')
        return np.frombuffer(msg.data, '<f4').reshape(msg.height, msg.width)

    def start(self):
        self.inputs()
        self.px.settle()
        self.inputs()
        self.altitude = self.pos[2]
        self.point, self.heading = spawn_point(self.cam[:2], self.yaw, self.obstacles, self.radius)
        sdf = (f'<sdf version="1.9"><include><uri>https://fuel.gazebosim.org/1.0/'
               f'openrobotics/models/{self.asset}</uri><name>{TARGET}</name>'
               '<static>true</static></include></sdf>')
        self.request('create', EntityFactory(name=TARGET, sdf=sdf, pose=pose_for(self.point, self.heading)))
        for _ in range(30):
            time.sleep(.05)
            models = self.request('scene/info', Empty(), Scene).model
            self.target_id = next((m.id for m in models if m.name == TARGET), None)
            if self.target_id is not None:
                break
        if self.target_id is None:
            raise RuntimeError('Gazebo could not create the target')
        self.inputs()
        self.px.engage(self.yaw)
        self.inputs()
        self.active = True
        self.previous = self.checked = time.monotonic()

    def step(self, keys):
        self.px.check()
        if self.px.mode != OFFBOARD:
            raise RuntimeError('PX4 left Offboard. Returning control to QGroundControl.')
        depth = self.inputs()
        now = time.monotonic()
        if now - self.checked >= 1.0:
            models = self.request('scene/info', Empty(), Scene, timeout=180).model
            if not any(m.name == TARGET and m.id == self.target_id for m in models):
                raise RuntimeError('Target was removed')
            self.checked = now
        dt = min(.08, now-self.previous)
        self.previous = now
        candidate, heading, velocity = motion(self.point, self.heading, keys, dt)
        stopped = False
        gap = np.linalg.norm(candidate-self.cam[:2])
        if not clear(candidate, self.obstacles, self.radius) or gap < MIN_GAP or gap > 12:
            candidate, velocity = self.point, np.zeros(2)
            stopped = True
        if heading != self.heading or np.any(candidate != self.point):
            pose = pose_for(candidate, heading)
            pose.id = self.target_id
            self.request('set_pose', pose, timeout=200)
            self.point, self.heading = candidate, heading
        self.reference = np.array([*self.point, GROUND+self.height])
        self.surface = depth_range(depth, self.reference, self.pos, self.rot, self.radius)
        self.distance = np.linalg.norm(self.point-self.cam[:2])
        speed, aim, self.state = guidance(self.cam[:2], self.yaw, self.point, velocity,
                                          self.obstacles, obstruction(depth))
        if stopped:
            self.state = 'Target blocked'
        climb = float(np.clip(self.altitude-self.pos[2], -.4, .4))
        self.px.setpoint(speed, aim, climb)

    def preview(self):
        msg = self.frames['rgb'][1]
        raw = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        img = raw[:, :msg.width*3].reshape(msg.height, msg.width, 3)
        view = cv2.resize(img, (720, 540))
        if self.active:
            marker = project(self.reference, self.pos, self.rot, RGB_ORIGIN, 720, 540, 1.74)
            if marker:
                u, v = marker[:2]
                cv2.circle(view, (u, v), 19, (10, 20, 25), 5)
                cv2.circle(view, (u, v), 19, (60, 255, 215), 2)
                cv2.drawMarker(view, (u, v), (60, 255, 215), cv2.MARKER_CROSS, 12, 2)
        return view

    def close(self):
        try:
            self.px.release()
        finally:
            if self.target_id is not None:
                try:
                    self.request('remove', Entity(id=self.target_id, type=Entity.MODEL))
                except RuntimeError as error:
                    print(error)
            for topic in self.topics:
                self.node.unsubscribe(topic)
            time.sleep(.3)


def window(session):
    root = tk.Tk()
    root.title('Baylands | Follow ' + session.kind + ' | PX4 SITL')
    root.resizable(False, False)
    root.configure(bg='#101923')
    image = tk.Label(root, bd=0)
    image.pack()
    status = tk.Label(root, bg='#101923', fg='#70f7cd', font=('DejaVu Sans', 13, 'bold'), pady=8)
    status.pack()
    tk.Label(root, text='F  Start    W/S  Forward / reverse    A/D  Turn    T  Cruise    Space  Stop target    Q  Hold & exit',
             bg='#101923', fg='white', font=('DejaVu Sans', 10), pady=8).pack()
    keys = set()
    cruise = False
    running = True
    begin = False

    def pause(event=None):
        nonlocal cruise
        cruise = False
        keys.clear()

    def quit_window():
        nonlocal running
        running = False

    def press(event):
        nonlocal cruise, begin
        k = event.keysym.lower()
        if k in ('q', 'escape'):
            quit_window()
        elif k == 'f' and not session.active:
            begin = True
        elif k == 'space':
            pause()
        elif session.active and k == 't':
            cruise = True
        elif session.active and k in ('w', 's', 'a', 'd'):
            if k in ('w', 's'):
                cruise = False
            keys.add(k)

    root.bind('<KeyPress>', press)
    root.bind('<KeyRelease>', lambda event: keys.discard(event.keysym.lower()))
    root.bind('<FocusOut>', pause)
    root.protocol('WM_DELETE_WINDOW', quit_window)
    try:
        while running:
            start = time.monotonic()
            root.update()
            if not running:
                break
            if begin and not session.active:
                status.configure(text='Switching Orbit / Hold to Offboard ...')
                root.update_idletasks()
                session.start()
                pause()
            if session.active:
                session.step(keys | ({'w'} if cruise else set()))
            else:
                session.px.read()
            text = session.state
            if session.distance is not None:
                surface = '--' if session.surface is None else f'{session.surface:.1f} m'
                text += f'    Gap {session.distance:.1f} m    Surface ~{surface}    '+('Cruise' if cruise else 'Manual')
            status.configure(text=text)
            image.photo = tk.PhotoImage(data=b'P6 720 540 255\n'+session.preview().tobytes(), format='PPM')
            image.configure(image=image.photo)
            time.sleep(max(0, .04-(time.monotonic()-start)))
    finally:
        root.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('kind', choices=ASSETS)
    args = parser.parse_args()
    cv2.setNumThreads(2)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    session = Session(args.kind)
    try:
        session.connect()
        window(session)
    except (RuntimeError, OSError) as error:
        raise SystemExit(str(error)) from error
    except KeyboardInterrupt:
        pass
    finally:
        session.close()


if __name__ == '__main__':
    main()
