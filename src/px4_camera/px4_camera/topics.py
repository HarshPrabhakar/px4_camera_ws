import os
import subprocess


def select(topics):
    cameras = [t for t in topics if t.endswith('/image') and '/model/x500_mono_cam_' in t]
    if not cameras and '/x500/front/image' in topics:
        return '/x500/front/image'
    if len(cameras) != 1:
        raise RuntimeError('Expected one X500 camera. Check gz topic -l and set GZ_CAMERA_TOPIC.')
    return cameras[0]


def discover():
    return os.getenv('GZ_CAMERA_TOPIC') or select(
        subprocess.check_output(['gz', 'topic', '-l'], text=True).splitlines())
