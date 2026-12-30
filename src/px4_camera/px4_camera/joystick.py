"""Read a Linux joystick alongside QGroundControl without grabbing the device."""
import os
import struct
import select
import time

EVENT = struct.Struct('=IhBB')
BUTTON, AXIS = 1, 2


def events(fd):
    """Keep both transitions even when press and release arrive in one read."""
    while True:
        try:
            data = os.read(fd, EVENT.size * 64)
        except BlockingIOError:
            return
        if not data:
            raise OSError('joystick disconnected')
        for _, value, kind, index in EVENT.iter_unpack(data):
            yield (kind & 0x7f, index), value, bool(kind & 128)


def snapshot(fd, state):
    for key, value, _ in events(fd):
        state[key] = value
    return state.copy()


def momentary(fd, state, ai, timeout=30):
    rest = state.copy()
    candidate = None
    released = False
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if not select.select([fd], [], [], max(0, deadline-time.monotonic()))[0]:
            break
        for key, value, init in events(fd):
            state[key] = value
            if init or key not in rest:
                raise ValueError('Joystick state reset. Restart calibration.')
            delta = abs(value-rest[key])
            if candidate == key and delta <= margin:
                released = True
                continue
            if delta < (1 if key[0] == BUTTON else 12000):
                continue
            if key == ai:
                raise ValueError('AI switch moved. Use a separate button for follow.')
            if key[0] == AXIS and key[1] < 4:
                raise ValueError('Flight stick moved. Keep sticks still during setup.')
            if candidate is None:
                candidate, pressed, margin = key, value, delta//4
                print(f'Detected {describe(key)}. Release it now.', flush=True)
            elif key != candidate:
                raise ValueError(f'Both {describe(candidate)} and {describe(key)} moved. '
                                 'Check for duplicate EdgeTX mixes.')
            elif delta > abs(pressed-rest[key]):
                pressed, margin = value, delta//4
        if released and abs(state[candidate]-rest[candidate]) <= margin:
            return candidate, pressed, margin
    if candidate is not None:
        raise ValueError(f'{describe(candidate)} did not return to rest. Use a momentary input.')
    raise ValueError('No follow input reached Linux. In your EdgeTX simulator model, '
                     'map the momentary switch as the Source of an unused mix '
                     '(e.g. CH9 in Classic USB mode). Then retry --check-controls.')


def describe(key):
    return f'{"button" if key[0] == BUTTON else "axis"} {key[1]}'


def learn(off, on):
    changes = [key for key, value in on.items() if key in off and
               abs(value - off[key]) >= (1 if key[0] == BUTTON else 16000)]
    if not changes:
        raise ValueError('No switch change detected. Leave the switch ON until after '
                         'Enter. Check the EdgeTX channel monitor if this repeats.')
    if len(changes) > 1:
        details = ', '.join(f'{describe(k)} ({off[k]} -> {on[k]})' for k in changes)
        raise ValueError(f'Multiple inputs changed: {details}. Move only one switch.')
    key = changes[0]
    if key[0] == AXIS and key[1] < 4:
        raise ValueError('First four axes reserved for sticks. Use an auxiliary channel.')
    return key


class Switch:
    def __init__(self, path, axis=None):
        self.state = {}
        self.fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
        try:
            if axis is not None:
                self.key = AXIS, axis
                initial = snapshot(self.fd, self.state).get(self.key)
                if axis < 4 or initial is None:
                    raise ValueError(f'Auxiliary axis {axis} unavailable on {path}.')
                if abs(initial) < 24000:
                    raise ValueError(f'Set axis {axis} to an end position before starting.')
                self.target = -32767 if initial > 0 else 32767
                self.tolerance = 12000
                print(f'Axis {axis}: AI OFF at startup ({initial}). Flip to enable.')
                return
            input('While disarmed, set an unused switch OFF and press Enter: ')
            off = snapshot(self.fd, self.state)
            input('Move only that switch ON and press Enter: ')
            on = snapshot(self.fd, self.state)
            self.key = learn(off, on)
            self.target = on[self.key]
            self.tolerance = abs(on[self.key] - off[self.key]) // 4
            print(f'AI switch learned on {describe(self.key)}. Return to OFF for standby.')
        except BaseException:
            self.close()
            raise

    def active(self):
        if self.fd is None:
            return False
        try:
            value = snapshot(self.fd, self.state)[self.key]
        except OSError as exc:
            self.close()
            print(f'AI disabled ({exc}). Reconnect and restart the detector.', flush=True)
            return False
        return abs(value - self.target) <= self.tolerance

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None


class FollowControls(Switch):
    """One joystick, two independent inputs. Learn the momentary input disarmed."""

    def __init__(self, path, axis):
        super().__init__(path, axis)
        try:
            input('Disarmed: leave AI OFF and release the follow button. Press Enter: ')
            rest = snapshot(self.fd, self.state)
            if abs(rest[self.key] - self.target) <= self.tolerance:
                raise ValueError('Return the AI switch to OFF before calibration.')
            print('Press and release ONLY the follow button once within 30 seconds. '
                  'No Enter needed.', flush=True)
            self.hold, self.pressed, self.margin = momentary(self.fd, self.state, self.key)
            print(f'Hold to follow on {describe(self.hold)}. Both controls OFF.')
        except BaseException:
            self.close()
            raise

    def read(self):
        enabled = self.active()
        if self.fd is None:
            raise OSError('Controller disconnected')
        return enabled, abs(self.state[self.hold] - self.pressed) <= self.margin


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description='Test joystick only. No PX4 or Gazebo connection.')
    parser.add_argument('--switch-axis', type=int, default=7)
    parser.add_argument('--joystick', default='/dev/input/js0')
    args = parser.parse_args()
    try:
        controls = FollowControls(args.joystick, args.switch_axis)
        try:
            print('Calibration passed. Test both controls. Ctrl+C exits.', flush=True)
            last = None
            while True:
                values = controls.read()
                if values != last:
                    print(f'AI {"ON" if values[0] else "OFF"} | button '
                          f'{"HELD" if values[1] else "RELEASED"}', flush=True)
                    last = values
                select.select([controls.fd], [], [], 1)
        finally:
            controls.close()
    except KeyboardInterrupt:
        pass
    except (OSError, EOFError, ValueError) as exc:
        raise SystemExit(str(exc))
