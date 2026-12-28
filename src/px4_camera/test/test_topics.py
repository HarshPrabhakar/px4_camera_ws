import pytest
from px4_camera.topics import select


def test_camera():
    stock = '/world/baylands/model/x500_mono_cam_0/link/camera_link/sensor/camera/image'
    old = '/x500/front/image'
    assert select([old]) == old
    assert select([old, stock]) == stock
    with pytest.raises(RuntimeError):
        select([])
    with pytest.raises(RuntimeError):
        select([stock, stock.replace('_0/', '_1/')])
