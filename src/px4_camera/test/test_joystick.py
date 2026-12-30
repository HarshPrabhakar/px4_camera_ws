import os
from unittest.mock import Mock

import numpy as np
import pytest

from px4_camera.joystick import AXIS, BUTTON, EVENT, Switch, learn
from px4_camera.tracking import Tracking


@pytest.mark.parametrize('kind,off,on', [(BUTTON, 1, 0), (AXIS, -32767, 32767)])
def test_switch_and_disconnect(monkeypatch, kind, off, on):
    reader, writer = os.pipe2(os.O_NONBLOCK)

    def emit(value, init=0):
        os.write(writer, EVENT.pack(0, value, kind | init, 5))

    prompts = iter([lambda: emit(off, 128), lambda: emit(on)])
    monkeypatch.setattr('builtins.input', lambda _: next(prompts)())
    switch = Switch(f'/proc/self/fd/{reader}')
    os.close(reader)
    assert switch.active()
    emit(off)
    assert not switch.active()
    emit(on)
    assert switch.active()
    os.close(writer)
    assert not switch.active()
    assert not switch.active()


@pytest.mark.parametrize('changes', [{}, {(AXIS, 2): 32000},
                                     {(BUTTON, 1): 1, (BUTTON, 2): 1}])
def test_reject_ambiguous_or_stick(changes):
    with pytest.raises(ValueError):
        learn(dict.fromkeys(changes, 0), changes)


def test_pause_discards_inflight_result():
    model = Tracking('unused', 'cpu', .5)
    model.frame = np.zeros((16, 16, 3), np.uint8)
    model.worker = Mock()
    model.pipe = Mock()
    model.pipe.recv.return_value = (1., 'CPU', [('person', .99, (1, 1, 8, 9))])
    model.tracker = Mock()
    model.pause()
    model.tracker.tracks.clear.assert_called_once()
    model.process(model.frame.copy(), 2.)
    model.tracker.update.assert_not_called()
    model.pipe.send.assert_called_once_with(2.)


@pytest.mark.parametrize('initial', [-32767, 32767])
def test_direct_axis_starts_off(initial):
    reader, writer = os.pipe2(os.O_NONBLOCK)
    try:
        os.write(writer, EVENT.pack(0, initial, AXIS | 128, 7))
        switch = Switch(f'/proc/self/fd/{reader}', 7)
        try:
            assert not switch.active()
            for value, expected in [(-initial, True), (0, False), (initial, False)]:
                os.write(writer, EVENT.pack(0, value, AXIS, 7))
                assert switch.active() == expected
        finally:
            switch.close()
    finally:
        os.close(reader)
        os.close(writer)


def test_learning_diagnostics():
    off = {(AXIS, 6): 0, (AXIS, 7): -32767}
    with pytest.raises(ValueError, match='No switch change'):
        learn(off, off)
    with pytest.raises(ValueError, match='axis 6.*axis 7'):
        learn(off, dict.fromkeys(off, 32767))


@pytest.mark.parametrize('hold', [(AXIS, 5), (BUTTON, 0)])
def test_independent_momentary_control(monkeypatch, hold):
    from px4_camera.joystick import FollowControls

    reader, writer = os.pipe2(os.O_NONBLOCK)
    def send(key, v):
        os.write(writer, EVENT.pack(0, v, *key))

    ai = AXIS, 7
    pressed = 1 if hold[0] == BUTTON else 32767
    send(ai, -32767)
    send(hold, 0)
    prompts = iter([0, pressed, 0])
    monkeypatch.setattr('builtins.input', lambda _: send(hold, next(prompts)))
    try:
        controls = FollowControls(f'/proc/self/fd/{reader}', 7)
        try:
            assert controls.read() == (False, False)
            send(ai, 32767)
            assert controls.read() == (True, False)
            send(hold, pressed)
            assert controls.read() == (True, True)
            send(hold, 0)
            assert controls.read() == (True, False)
        finally:
            controls.close()
    finally:
        os.close(reader)
        os.close(writer)
