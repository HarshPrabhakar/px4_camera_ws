"""Controlled person boxes on measured Baylands timestamps. No ROS graph or flight."""
import csv
from pathlib import Path
import sys

import numpy as np

from px4_camera.bytetrack import ByteTracker

ROOT = Path(__file__).resolve().parents[1]
TIMES = sorted({int(r['stamp_ns']) for r in csv.DictReader(
    (ROOT/'reports/milestone6/baylands/measurements.csv').read_text().splitlines())})
RED, BLUE = (30, 40, 190), (180, 70, 30)


def step(tracker, now, people):
    image = np.zeros((180, 480, 3), np.uint8)
    boxes = []
    for x, color in people:
        image[30:150, x:x+40] = color
        boxes.append(('person', .93, (x, 30, x+40, 150)))
    if type(tracker) is ByteTracker:
        tracker.update(boxes, now)
    else:
        tracker.update(boxes, now, image)
    return [row[-1] for row in tracker.visible(now, 480, 180)]


def trial(kind, tracker, gap):
    start, end = next((i, j) for i in range(5, len(TIMES)-2)
                      for j in range(i+1, len(TIMES)-1)
                      if TIMES[j]-TIMES[i] == round(gap*1e9))
    tracker.next_id = 1024
    ids, delay, ambiguous = [], None, False
    for k in range(start-5, end+2):
        people = [(100, RED)]
        if kind == 'twins':
            people = [(75, RED), (125, RED)]
        if start < k < end:
            people = []
        if k >= end:
            people = {'pan': [(145, RED)], 'replacement': [(100, BLUE)],
                      'twins': [(100, RED)]}.get(kind, [(100, RED)])
        result = step(tracker, TIMES[k]/1e9, people)
        if k >= end:
            ambiguous |= bool(getattr(tracker, 'ambiguous', ()))
            if result and not ids:
                ids = result
                delay = (TIMES[k]-TIMES[end])/1e6
    same = kind in ('gap', 'pan')
    switched = int(same and bool(ids) and ids != [1024])
    wrong = int(kind == 'replacement' and 1024 in ids)
    return [kind, gap, TIMES[start], TIMES[end], ids[0] if ids else '',
            switched, int(same and ids != [1024]), wrong, int(ambiguous),
            delay if same and ids == [1024] else '']


def gazebo_check():
    """Use real sensor stamps and YOLO boxes, injecting a controlled detection gap."""
    import os
    import subprocess
    import tempfile
    import time
    import uuid
    from check_geolocation import moving_scene, stop, RGB_TOPIC
    from px4_camera.camera import Camera, camera_message
    from px4_camera.detector import bgr_image
    from px4_camera.recovery import RecoveryTracker
    from px4_camera.yolo import Yolo

    os.environ['GZ_PARTITION'] = 'memory_'+uuid.uuid4().hex
    model = Yolo(str(ROOT/'.models/yolox_s.onnx'))
    with tempfile.TemporaryDirectory() as tmp:
        scene = Path(tmp)/'fixture.sdf'
        moving_scene(scene)
        server = subprocess.Popen(['gz', 'sim', '-s', '-r', '--headless-rendering', str(scene)],
                                  start_new_session=True)
        camera = None
        try:
            camera = Camera(RGB_TOPIC)
            trackers = [ByteTracker(), RecoveryTracker()]
            for tracker in trackers:
                tracker.next_id = 1024
            deadline = time.monotonic()+45
            warm = 0
            last = None
            returned = []
            while time.monotonic() < deadline:
                msg = camera.read(.2)
                if msg is None:
                    continue
                now = msg.header.stamp.sec + msg.header.stamp.nsec/1e9
                if last is not None and now-last < 1.1:
                    trackers[0].update([], now)
                    trackers[1].update([], now)
                    continue
                image = bgr_image(camera_message(msg, msg.data, False), msg.data)
                detections = [d for d in model.detect(image, .5) if d[0] == 'person']
                if len(detections) != 1:
                    continue
                trackers[0].update(detections, now)
                trackers[1].update(detections, now, image)
                ids = [[r[-1] for r in tr.visible(now, 1280, 960)] for tr in trackers]
                if last is None:
                    warm += 1
                    if warm == 6:
                        assert ids == [[1024], [1024]]
                        last = now
                    continue
                returned.append((round(now-last, 4), ids))
                if len(returned) == 2:
                    print('Return gap seconds, legacy IDs, memory IDs', returned)
                    assert returned[0][1] == [[], [1024]] and ids == [[1025], [1024]]
                    print('PASS: same YOLO observations, recovery on first return')
                    return
            raise RuntimeError('No stable person measurement in the private sensor fixture')
        finally:
            if camera is not None:
                camera.close()
            stop(server)


def main():
    if '--gazebo' in sys.argv:
        return gazebo_check()
    out = csv.writer(sys.stdout, lineterminator='\n')
    out.writerow(['tracker', 'scenario', 'gap_s', 'last_ns', 'return_ns', 'return_id',
                  'id_switch', 'fragment', 'false_reuse', 'ambiguous', 'recovery_ms'])
    variants = [('legacy', ByteTracker)]
    if '--baseline' not in sys.argv:
        from px4_camera.recovery import RecoveryTracker
        variants.append(('memory', RecoveryTracker))
    for name, cls in variants:
        for gap in (.5, 1., 1.1, 2., 3.):
            out.writerow([name, *trial('gap', cls(), gap)])
        for scenario in ('pan', 'replacement', 'twins'):
            out.writerow([name, *trial(scenario, cls(), 1.)])


if __name__ == '__main__':
    main()
