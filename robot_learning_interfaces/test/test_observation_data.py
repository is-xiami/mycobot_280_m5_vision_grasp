# Copyright 2026 xiami
# SPDX-License-Identifier: Apache-2.0

"""Test data-layout and timestamp risks independently of the running simulator."""
from types import SimpleNamespace

import numpy as np
import pytest

from robot_learning_interfaces.camera_interface import depth_meters, validate_images
from robot_learning_interfaces.robot_state_interface import RobotStateBuffer


def test_big_endian_padded_depth_and_invalid_values():
    """Respect row padding, endianness and invalid-depth semantics."""
    payload = np.array([1.5, float('inf'), 99.0, -1.0, 2.5, 99.0], dtype='>f4')
    image = SimpleNamespace(
        encoding='32FC1', is_bigendian=True, width=2, height=2,
        step=12, data=payload.tobytes(),
    )
    values = depth_meters(image)
    assert values[0, 0] == 1.5 and values[1, 1] == 2.5
    assert np.isnan(values[0, 1]) and np.isnan(values[1, 0])


def test_millimeters_and_truncated_payload():
    """Convert uint16 depth to meters and reject incomplete rows."""
    image = SimpleNamespace(
        encoding='16UC1', is_bigendian=False, width=2, height=1,
        step=4, data=np.array([1000, 0], dtype='<u2').tobytes(),
    )
    assert depth_meters(image)[0, 0] == 1.0
    assert np.isnan(depth_meters(image)[0, 1])
    image.data = b''
    with pytest.raises(ValueError):
        depth_meters(image)


def test_state_time_tolerance_and_clock_reset():
    """Reject stale states and discard the old simulation clock epoch."""
    buffer = RobotStateBuffer()

    def state(sec):
        return SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=0)),
        )
    buffer.add(state(10))
    assert buffer.nearest(state(11).header.stamp, 0.05) is None
    buffer.add(state(1))
    assert len(buffer.states) == 1
    assert buffer.nearest(state(1).header.stamp, 0.05)[1] == 0


def test_nonfinite_intrinsics_are_rejected():
    """Do not accept NaN focal lengths as valid camera calibration."""
    header = SimpleNamespace(frame_id='camera')
    image = SimpleNamespace(
        width=1, height=1, header=header, encoding='rgb8', step=3, data=b'abc',
    )
    info = SimpleNamespace(width=1, height=1, header=header, k=[float('nan')] * 9)
    with pytest.raises(ValueError):
        validate_images(image, image, info)
