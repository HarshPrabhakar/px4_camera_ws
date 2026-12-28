from px4_camera.bytetrack import ByteTracker


def det(label='person', x=20, score=.9):
    return label, score, (x, 10, x + 40, 80)


def ids(tracker, stamp):
    return [d[-1] for d in tracker.visible(stamp, 1280, 960)]


def test_low_score_can_rescue_but_never_start_or_revive():
    tracker = ByteTracker()
    tracker.update([det(score=.3)], 0)
    assert not ids(tracker, 0)
    tracker.update([det()], .1)
    tracker.update([det()], .15)
    tracker.update([det(score=.25)], .2)
    assert ids(tracker, .2) == [1]
    tracker.update([], .3)
    tracker.update([det(score=.25)], .4)
    assert not ids(tracker, .4)
    tracker.update([det()], .5)
    assert ids(tracker, .5) == [1]
    tracker.update([det()], 2)
    assert not ids(tracker, 2)
    tracker.update([det()], 2.1)
    assert ids(tracker, 2.1) == [2]


def test_classes_reordering_and_vehicle_label_change():
    tracker = ByteTracker()
    tracker.update([det(), det('car'), det(x=200)], 0)
    tracker.update([det(x=201), det('truck'), det(x=21)], .1)
    rows = tracker.visible(.1, 1280, 960)
    assert [(d[0], d[3]) for d in rows] == [('person', 1), ('truck', 2), ('person', 3)]
    assert rows[2][2][0] > 190


def test_prediction_and_time_reset():
    tracker = ByteTracker()
    tracker.update([det()], 1)
    tracker.update([det(x=26)], 1.1)
    predicted = tracker.visible(1.2, 1280, 960)
    assert predicted[0][2][0] > 26
    assert not ids(tracker, 1.5)
    tracker.update([det()], 0)
    assert ids(tracker, 0) == [2]


def test_seven_tracks_survive_camera_motion_and_one_missed_detection():
    tracker = ByteTracker()
    for i in range(20):
        objects = [det('person' if j < 4 else 'car', 20 + j*120 + i*4) for j in range(7)]
        if i == 5:
            objects.pop(2)
        tracker.update(objects[::-1] if i % 2 else objects, i / 15)
        visible = tracker.visible(i / 15 + .033, 1280, 960)
        expected = [1, 2, 4, 5, 6, 7] if i == 5 else list(range(1, 8))
        assert [row[3] for row in sorted(visible, key=lambda row: row[2][0])] == expected


def test_one_frame_false_positive_is_not_displayed():
    tracker = ByteTracker()
    tracker.update([det()], 0)
    tracker.update([det(), det('car', 250)], .1)
    assert ids(tracker, .1) == [1]
    tracker.update([det()], .2)
    assert len(tracker.tracks) == 1
