# Copyright 2026 xiami
# SPDX-License-Identifier: Apache-2.0

"""RGB-D color geometry independent of simulator state."""
import cv2
import numpy as np


def rotation(q):
    """Convert xyzw quaternion into camera-to-base rotation."""
    x, y, z, w = q
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ])


def detect(rgb, depth, intrinsics, camera_pose, config):
    """Estimate a known-size cube center from the observed top face."""
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    mask = cv2.inRange(hsv, np.array(config['hsv_lower']), np.array(config['hsv_upper']))
    mask |= cv2.inRange(
        hsv, np.array(config['hsv_lower_wrap']), np.array(config['hsv_upper_wrap']),
    )
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    k = np.array(intrinsics).reshape(3, 3)
    r, t = rotation(camera_pose['xyzw']), np.array(camera_pose['xyz_m'])
    for contour in sorted(contours, key=cv2.contourArea, reverse=True):
        if cv2.contourArea(contour) < config['min_area_px']:
            continue
        region = np.zeros_like(mask)
        cv2.drawContours(region, [contour], -1, 255, cv2.FILLED)
        valid = (region > 0) & np.isfinite(depth)
        valid &= (depth >= config['min_depth_m']) & (depth <= config['max_depth_m'])
        v, u = np.nonzero(valid)
        if u.size < 20:
            continue
        z = depth[v, u]
        camera = np.column_stack(((u-k[0, 2])*z/k[0, 0], (v-k[1, 2])*z/k[1, 1], z))
        base = camera @ r.T + t
        top = base[base[:, 2] >= np.quantile(base[:, 2], 0.95)-config['top_band_m']]
        if len(top) < 15:
            continue
        rect = cv2.minAreaRect(top[:, :2].astype(np.float32))
        size = config['object_size_m']
        if (max(rect[1]) > size*config['max_top_extent_ratio']
                or min(rect[1]) < size*config['min_top_extent_ratio']):
            continue
        height = float(np.median(top[:, 2]))
        return {
            'center_m': [float(rect[0][0]), float(rect[0][1]), height-size/2],
            'top_z_m': height, 'top_extent_m': list(rect[1]),
            'pixel_area': float(cv2.contourArea(contour)),
            'point_count': int(len(base)), 'orientation_estimated': False,
        }
    return None
