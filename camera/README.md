# camera — the eyes (Task 3)

Kinect v2 above the table, connected to the Mac via USB 3. Delivers a colour
image and a depth map of the play area.

## Contract

Everything else only talks to the `Camera` protocol in
[`frame.py`](src/roberta_camera/frame.py):

```python
frame = camera.get_frame()
frame.color      # HxWx3 uint8 RGB
frame.depth      # HxW float32, millimetres
frame.color_png()
```

`FakeCamera` implements the same protocol without hardware, so `ui/` can be
built in parallel.

## Open work

- [ ] `KinectCamera` in `kinect.py` (libfreenect2 + Python binding, check licence)
- [ ] Crop / rectify to the table area
- [ ] Detect objects (colour + height above table) and the robot's pose
