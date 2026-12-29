"""Shared synthetic camera geometry and on-wire state for line vision tests."""

from types import SimpleNamespace

import cv2
import numpy as np

# At unit camera height this fixture gives 1 mm/px and a 15 px tape.
K = np.array(((1000., 0., 500.), (0., 1000., 500.), (0., 0., 1.)))
MOUNT = np.array(((0., -1., 0., .10), (-1., 0., 0., 0.),
                  (0., 0., -1., -.015), (0., 0., 0., 1.)))
SHAPE = (1000, 1000)
PROFILE = SimpleNamespace(intrinsics=SimpleNamespace(
    width=SHAPE[1], height=SHAPE[0], camera_matrix=K, distortion=np.zeros(5)), t_fcu_camera=MOUNT)


def packet(line=True, width=15):
    """A real JPEG so both adapters consume exactly the same decompressed pixels."""
    image = np.full(SHAPE, 210, np.uint8)
    if line:
        image[60:940, 323:323 + width] = 25
    return cv2.imencode(".jpg", image)[1].tobytes()


def state(t, **values):
    """Use the exact wire representation and a nonzero local origin in all tests."""
    return {
        "task": 1, "segment": 2, "generation": 7, "session": "odin-a", "revision": 0,
        "known": True, "now_ns": t, "raw_ns": t, "raw_arrival_ns": t,
        "raw": [0., 0., 1.025], "xyzw": [0., 0., 0., 1.],
        "start": [0., 0.], "goal": [8., 0.], "ground_z": .07, "origin": [.1, .03, .06],
        "corrected": False, "yaw": 0., "translation": [0., 0.],
    } | values
