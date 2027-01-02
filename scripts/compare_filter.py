"""Offline scoring only. Truth is never a filter input or a ROS publication."""
import argparse
import csv
from itertools import groupby
from pathlib import Path
from time import perf_counter_ns

import numpy as np
from geometry_msgs.msg import Point
from px4_camera_interfaces.msg import FilteredObject, WorldObject, WorldObjectArray
from px4_geolocation.position_filter import Config, FilterBank

ROOT = Path(__file__).resolve().parents[1]


def frame(t, samples):
    msg = WorldObjectArray(enabled=True)
    msg.header.frame_id = 'baylands_enu'
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(t, 10**9)
    for identity, label, xyz in samples:
        obj = WorldObject(valid=xyz is not None)
        obj.camera.box.label = label
        obj.camera.box.track_id = identity
        if obj.valid:
            obj.position = Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))
        msg.objects.append(obj)
    return msg


def replay(path, config):
    bank = FilterBank(config)
    with path.open() as f:
        for t, rows in groupby(csv.DictReader(f), key=lambda r: int(r['stamp_ns'])):
            samples, references = [], {}
            for r in rows:
                identity = int(r['track_id'])
                raw = None
                if r['error3d_m']:
                    truth = np.array([float(r['truth_'+a]) for a in 'xyz'])
                    # M6 stores residual = estimate minus independent surface point.
                    raw = truth + [float(r['d'+a+'_m']) for a in 'xyz']
                    references[identity] = (truth, raw)
                samples.append((identity, r['label'], raw))
            msg = frame(t, samples)
            before = perf_counter_ns()
            out = bank.update(msg)
            elapsed = (perf_counter_ns()-before)/1e6
            for obj in out.objects:
                if obj.track_id in references:
                    truth, raw = references[obj.track_id]
                    p = obj.position
                    yield (r['scenario'], t, obj.track_id, truth, raw, np.array([p.x, p.y, p.z]),
                           obj.state, obj.speed_mps, elapsed)


def rms(vectors):
    return float(np.sqrt(np.mean(np.sum(vectors**2, axis=1))))


def summarize(rows):
    raw, filtered, jumps, smooth, delays, speeds = [], [], [], [], [], []
    for identity in sorted({r[2] for r in rows}):
        track = [r for r in rows if r[2] == identity]
        t = np.array([r[1] for r in track])*1e-9
        truth, x, y = (np.stack([r[k] for r in track]) for k in (3, 4, 5))
        raw.extend(x-truth)
        filtered.extend(y-truth)
        if len(track) > 1:
            jumps.extend(np.diff(x, axis=0))
            smooth.extend(np.diff(y, axis=0))
        if track[0][0] == 'moving_targets':
            velocity = np.polyfit(t-t[0], truth, 1)[0]
            # Incremental along-track delay relative to raw, positive means trailing.
            delays.extend((x-y) @ velocity / (velocity @ velocity)*1000)
            speeds.extend([abs(r[7]-np.linalg.norm(velocity)) for r in track if np.isfinite(r[7])])
    return dict(n=len(rows), raw_rmse_m=rms(np.array(raw)), filtered_rmse_m=rms(np.array(filtered)),
                raw_step_rms_m=rms(np.array(jumps)), filtered_step_rms_m=rms(np.array(smooth)),
                rejected=sum(row[6] != FilteredObject.MEASURED for row in rows),
                median_added_lag_ms=np.median(delays) if delays else '',
                p95_abs_shift_ms=np.percentile(np.abs(delays), 95) if delays else '',
                speed_samples=len(speeds), speed_mae_mps=np.mean(speeds) if speeds else '')


def response(config):
    """20 Hz clean stop-to-cruise test with a known 1 m/s eastward ramp."""
    bank = FilterBank(config)
    positions, speeds = [], []
    for step in range(-20, 61):
        t = (step+21)*50_000_000
        x = max(0., step*.05)
        o = bank.update(frame(t, [(1, 'car', [x, 0., 0.])])).objects[0]
        if step >= 0:
            positions.append(x-o.position.x)
            speeds.append(o.speed_mps)
    return np.max(positions), np.flatnonzero(np.array(speeds) >= .9)[0]*.05


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT/'build/filter_check/comparison.csv')
    args = parser.parse_args()
    config = Config()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('w', newline='') as f:
        writer = None
        for name in ('baylands', 'motion'):
            rows = replay(ROOT/'reports/milestone6'/name/'measurements.csv', config)
            for scenario, group in groupby(rows, key=lambda r: r[0]):
                items = list(group)
                result = dict(scenario=scenario, **summarize(items))
                if writer is None:
                    writer = csv.DictWriter(f, result.keys(), lineterminator='\n')
                    writer.writeheader()
                writer.writerow(result)
                if name == 'baylands':
                    print('Seven-track update median ms', np.median([r[-1] for r in items]))
    print(args.output.read_text())
    print('1 m/s onset: peak trailing distance (m), first 90% speed (s)', response(config))


if __name__ == '__main__':
    main()
