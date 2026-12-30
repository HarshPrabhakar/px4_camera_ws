#!/usr/bin/python3 -s
"""Animate randomized traffic on the Baylands road without commanding PX4."""
import argparse
import os
import random
import re
import sys
import time
from math import atan2, cos, pi, sin, tau
from pathlib import Path

if __name__ == '__main__' and sys.prefix != sys.base_prefix:
    os.execv('/usr/bin/python3', ['/usr/bin/python3', '-s', *sys.argv])

import numpy as np
from scipy.interpolate import CubicSpline
from gz.msgs10.clock_pb2 import Clock
from gz.msgs10.entity_factory_v_pb2 import EntityFactory_V
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from field import Empty, Entity, Node, Scene, call

# Midpoints of the two road edges in baylands_03.DAE + park pose (205,155,-1).
ROAD = np.array([
    (9.44, -19.88, -0.35),
    (33.64, -68.34, -0.69),
    (40.5, -82.08, -0.76),
    (52.66, -106.43, -0.75),
    (56.62, -112.86, -0.73),
    (60.64, -119.25, -0.69),
    (64.77, -125.54, -0.56),
    (69.06, -131.71, -0.49),
    (73.56, -137.71, -0.45),
    (78.34, -143.48, -0.38),
    (83.45, -149.0, -0.34),
    (88.94, -154.21, -0.41),
    (94.86, -159.08, -0.41),
    (101.28, -163.56, -0.5),
    (108.23, -167.6, -0.62),
    (115.79, -171.16, -0.67),
    (124.13, -174.23, -0.71),
    (132.92, -176.68, -0.75),
    (142.6, -178.55, -0.78),
    (153.1, -179.76, -0.86),
    (164.47, -180.29, -0.94),
    (175.82, -180.08, -0.97),
    (186.31, -179.18, -1.06),
    (196.05, -177.67, -1.05),
    (205.16, -175.63, -1.01),
    (213.77, -173.13, -1.01),
    (221.99, -170.24, -0.92),
    (229.94, -167.05, -0.92),
    (237.74, -163.63, -0.87),
    (245.51, -160.05, -0.74),
    (253.37, -156.41, -0.69),
    (261.44, -152.76, -0.73),
    (269.84, -149.18, -0.62),
    (278.69, -145.77, -0.57),
])
STATIONS = np.r_[0., np.cumsum(np.linalg.norm(np.diff(ROAD[:, :2], axis=0), axis=1))]
LENGTH = float(STATIONS[-1])
CENTER = CubicSpline(STATIONS, ROAD, bc_type='natural')
FUEL = Path.home() / '.gz/fuel/fuel.gazebosim.org/openrobotics/models'
PARTS = ('body', 'thigh_l', 'shin_l', 'arm_l', 'forearm_l',
         'thigh_r', 'shin_r', 'arm_r', 'forearm_r')
OWNED = re.compile(r'road_demo_(car_[1-8]|runner_[1-8]_(' + '|'.join(PARTS) + '))')


def route(distance, runner=False):
    """Two curved lanes joined by semicircles. Runners use the outer loop."""
    radius = 3.65 if runner else 1.43
    extra = 4 if runner else 0
    length = LENGTH + 2 * extra
    half = length + pi * radius
    d = distance % (2 * half)
    reverse = d >= half
    d %= half
    angle = max(0., (d - length) / radius)
    along = min(d, length) + radius * sin(angle) - extra
    across = -radius * cos(angle)
    if reverse:
        along, across, angle = LENGTH - along, -across, angle + pi
    x, y, elevation = CENTER(along)
    dx, dy, _ = CENTER(along, 1)
    heading = atan2(dy, dx)
    c, s = cos(heading), sin(heading)
    x -= s * across
    y += c * across
    z = elevation - .009 * across
    return x, y, z, heading + angle


def pose(name, x, y, z, yaw, pitch=0):
    p = Pose(name=name)
    p.position.x, p.position.y, p.position.z = x, y, z
    cy, sy, cp, sp = cos(yaw/2), sin(yaw/2), cos(pitch/2), sin(pitch/2)
    q = p.orientation
    q.w, q.x, q.y, q.z = cy*cp, -sy*sp, cy*sp, sy*cp
    return p


def oval(name, radii, color, center='0 0 0'):
    return f"""<visual name="{name}"><pose>{center} 0 0 0</pose>
    <geometry><ellipsoid><radii>{radii}</radii></ellipsoid></geometry>
    <material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material></visual>"""


def runner_visuals(shirt):
    skin, pants, shoes = '.69 .39 .24', '.045 .08 .16', '.92 .94 .95'
    yield (oval('shirt', '.145 .213 .323', shirt, '0 0 .285') +
           oval('hips', '.14 .167 .12', pants) +
           oval('neck', '.067 .068 .1', skin, '0 0 .596') +
           oval('head', '.107 .099 .14', skin, '.025 0 .754') +
           oval('hair', '.111 .102 .08', '.07 .04 .03', '0 0 .83'))
    for _ in range(2):
        yield oval('thigh', '.093 .084 .255', pants, '0 0 -.205')
        yield (oval('shin', '.068 .062 .24', pants, '0 0 -.202') +
               oval('shoe', '.135 .063 .06', shoes, '.056 0 -.425'))
        yield oval('sleeve', '.067 .063 .193', shirt, '0 0 -.148')
        yield (oval('forearm', '.047 .046 .157', skin, '0 0 -.125') +
               oval('hand', '.051 .048 .075', skin, '0 0 -.295'))


def stride(x, y, z, yaw, phase):
    # Limb origins are hips, knees, shoulders and elbows. Opposite arms swing together
    # with the advancing legs. Set hip height from the lowest foot in each stride.
    legs = []
    for side in (1, -1):
        swing = side * sin(phase)
        thigh = -.24 - .63*swing
        shin = thigh + .66 + .56*side*cos(phase)
        legs.append((side, thigh, shin, .60*swing + .45))
    hip = max(.41*cos(a) + .425*cos(b) + .06 - .056*sin(b)
              for _, a, b, _ in legs) + .04*cos(phase)**2

    def joint(forward, lateral, height, pitch):
        return (x + forward*cos(yaw) - lateral*sin(yaw),
                y + forward*sin(yaw) + lateral*cos(yaw), z + hip + height, yaw, pitch)

    yield joint(0, 0, 0, .13)
    for side, thigh, shin, arm in legs:
        yield joint(0, side*.09, 0, thigh)
        yield joint(-.41*sin(thigh), side*.09, -.41*cos(thigh), shin)
        yield joint(.06, side*.207, .475, arm)
        yield joint(.06-.30*sin(arm), side*.207, .475-.30*cos(arm), arm-1.42)


def traffic(cars, people, seed, near=False):
    rng = random.Random(seed)
    for runner, count in [(False, cars), (True, people)]:
        if not count:
            continue
        loop = 2*(LENGTH + 8 + pi*3.65) if runner else 2*(LENGTH + pi*1.43)
        gap = loop/count
        offset = rng.uniform(0, gap)
        speed = rng.uniform(2.3, 3.6) if runner else rng.uniform(4, 7)
        for i in range(count):
            start = offset + gap*(i + rng.uniform(-.15, .15))
            if near:
                start = (7 if runner else 1) + gap*i
            if runner:
                prefix = f'road_demo_runner_{i+1}_'
                shirt = rng.choice(['.95 .14 .04', '.05 .55 .91', '.95 .77 .08', '.18 .71 .26'])
                for part, visual in zip(PARTS, runner_visuals(shirt), strict=True):
                    name = prefix + part
                    sdf = (f'<sdf version="1.9"><model name="{name}"><static>true</static>'
                           f'<link name="link">{visual}</link></model></sdf>')
                    yield name, sdf, start, speed, part
            else:
                name = f'road_demo_car_{i+1}'
                asset = rng.choice(['pickup', 'suv'])
                models = sorted((FUEL / asset).glob('*/model.sdf'))
                if not models:
                    raise SystemExit(f'Missing {asset} in Fuel cache. Run scripts/field.py spawn first.')
                uri = models[-1].parent.as_uri()
                sdf = (f'<sdf version="1.9"><include><uri>{uri}</uri><name>{name}</name>'
                       '<static>true</static></include></sdf>')
                yield name, sdf, start, speed, None


def frame(plan, seconds):
    msg = Pose_V()
    for name, _, start, speed, part in plan:
        # Bounded individual pace changes keep the randomized gaps from closing.
        d = start + speed*seconds + (.35 if part else 1.25)*sin(seconds + start)
        if part is None:
            p = pose(name, *route(d))
        else:
            if part == 'body':
                joints = stride(*route(d, True), tau*d/2.05)
            p = pose(name, *next(joints))
        msg.pose.append(p)
    return msg


def present(node):
    return {m.name: m.id for m in call(node, 'scene/info', Empty(), Scene).model
            if OWNED.fullmatch(m.name)}


def clear(node, names):
    for name, ident in present(node).items():
        if name in names:
            call(node, 'remove', Entity(id=ident, type=Entity.MODEL))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', nargs='?', default='run', choices=['run', 'clear', 'status'])
    parser.add_argument('--cars', type=int, choices=range(9), default=3)
    parser.add_argument('--people', type=int, choices=range(9), default=3)
    parser.add_argument('--seed', type=int)
    parser.add_argument('--near', action='store_true', help='Start first targets near launch')
    parser.add_argument('--pace', type=float, default=1., help='Speed multiplier from 0.1 to 1')
    parser.add_argument('--duration', type=float, help='Stop after this many simulation seconds')
    args = parser.parse_args()
    if not .1 <= args.pace <= 1:
        parser.error('Use --pace between 0.1 and 1.')
    if not args.cars + args.people or (args.duration is not None and args.duration <= 0):
        parser.error('Use at least one target and a positive duration.')
    node = Node()
    current = present(node)
    if args.action == 'clear':
        clear(node, current)
        return
    if args.action == 'status':
        print(*sorted(n for n in current if n.endswith('_body') or '_car_' in n), sep='\n')
        return
    if current:
        raise SystemExit('Traffic already present. Stop the previous run or use traffic.py clear.')
    plan = list(traffic(args.cars, args.people, args.seed, args.near))
    names = {item[0] for item in plan}
    clock = None

    def tick(msg):
        nonlocal clock
        clock = msg.sim.sec + msg.sim.nsec * 1e-9

    topic = '/world/baylands/clock'
    if not node.subscribe(Clock, topic, tick):
        raise SystemExit(f'Unable to subscribe to {topic}')
    batch = EntityFactory_V()
    for item, p in zip(plan, frame(plan, 0).pose):
        batch.data.add(name=item[0], sdf=item[1], pose=p, allow_renaming=False)
    try:
        call(node, 'create_multiple', batch)
        deadline = time.monotonic() + 10
        while clock is None or set(present(node)) != names:
            if time.monotonic() > deadline:
                raise SystemExit(f'Check Baylands clock and missing models: {names-set(present(node))}')
            time.sleep(.1)
        ids = present(node)
        start = clock
        print(f'{args.cars} cars, {args.people} runners. Ctrl+C clears traffic.', flush=True)
        last = -1
        while True:
            elapsed = clock - start
            if args.duration is not None and elapsed >= args.duration:
                break
            if elapsed < 0:
                break
            if elapsed != last:
                poses = frame(plan, elapsed * args.pace)
                for p in poses.pose:
                    p.id = ids[p.name]
                call(node, 'set_pose_vector', poses)
                last = elapsed
            time.sleep(1/30)
    except KeyboardInterrupt:
        pass
    finally:
        node.unsubscribe(topic)
        clear(node, names)


if __name__ == '__main__':
    main()
