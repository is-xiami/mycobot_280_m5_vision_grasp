# Copyright 2026 xiami
# SPDX-License-Identifier: Apache-2.0

"""Check projection, optical-axis convention and invalid-depth rejection."""
import numpy as np

from robot_perception.geometry import detect


def config():
    """Provide a small known-cube test configuration."""
    return {
        'object_size_m': 0.03, 'min_area_px': 30,
        'hsv_lower': [0, 120, 80], 'hsv_upper': [10, 255, 255],
        'hsv_lower_wrap': [170, 120, 80], 'hsv_upper_wrap': [179, 255, 255],
        'min_depth_m': 0.1, 'max_depth_m': 2.0, 'top_band_m': 0.006,
        'min_top_extent_ratio': 0.75, 'max_top_extent_ratio': 1.3,
    }


def test_downward_camera_projection_and_cube_center():
    """Recover center below the observed top plane with the proper optical axes."""
    rgb = np.zeros((100, 100, 3), dtype=np.uint8)
    rgb[40:70, 40:70, 0] = 255
    depth = np.full((100, 100), 0.5, dtype=np.float32)
    pose = {'xyzw': [1, 0, 0, 0], 'xyz_m': [0, 0, 1]}
    result = detect(rgb, depth, [500, 0, 50, 0, 500, 50, 0, 0, 1], pose, config())
    assert result is not None
    assert np.allclose(result['center_m'], [0.0045, -0.0045, 0.485], atol=1e-5)


def test_reject_empty_depth_and_oversized_background():
    """Do not mistake invalid depth or a large red wall for the target cube."""
    rgb = np.zeros((100, 100, 3), dtype=np.uint8)
    rgb[:, :, 0] = 255
    pose = {'xyzw': [1, 0, 0, 0], 'xyz_m': [0, 0, 1]}
    k = [500, 0, 50, 0, 500, 50, 0, 0, 1]
    assert detect(rgb, np.full((100, 100), np.nan), k, pose, config()) is None
    assert detect(rgb, np.full((100, 100), 0.5), k, pose, config()) is None


def test_reject_only_partially_visible_top_face():
    """Reject a narrow visible fragment instead of treating it as a full cube."""
    rgb = np.zeros((100, 100, 3), dtype=np.uint8)
    rgb[40:70, 40:50, 0] = 255
    result = detect(
        rgb, np.full((100, 100), 0.5),
        [500, 0, 50, 0, 500, 50, 0, 0, 1],
        {'xyzw': [1, 0, 0, 0], 'xyz_m': [0, 0, 1]}, config(),
    )
    assert result is None
