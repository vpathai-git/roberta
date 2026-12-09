import numpy as np

from roberta_camera import FakeCamera


def test_fake_frame_shapes_and_png():
    frame = FakeCamera(width=320, height=240).get_frame()
    assert frame.color.shape == (240, 320, 3)
    assert frame.color.dtype == np.uint8
    assert frame.depth.shape == (240, 320)
    assert frame.depth.dtype == np.float32
    assert frame.color_png().startswith(b"\x89PNG")
