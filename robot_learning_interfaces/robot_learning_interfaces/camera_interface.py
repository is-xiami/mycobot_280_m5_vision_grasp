# Copyright 2026 xiami
# SPDX-License-Identifier: Apache-2.0

"""Validation and depth conversion for synchronized RGB-D observations."""
import numpy as np


def stamp_seconds(stamp):
    """Convert a ROS timestamp to seconds."""
    return stamp.sec + stamp.nanosec * 1e-9


def depth_meters(image, uint16_scale=0.001):
    """Read padded/endian-aware depth without interpreting invalid pixels as zero."""
    types = {'32FC1': ('f4', 1.0), '16UC1': ('u2', uint16_scale)}
    if image.encoding not in types:
        raise ValueError('Unsupported depth encoding: ' + image.encoding)
    kind, scale = types[image.encoding]
    dtype = np.dtype(('>' if image.is_bigendian else '<') + kind)
    if image.step < image.width * dtype.itemsize:
        raise ValueError('Depth row stride is smaller than its pixels')
    if len(image.data) < image.step * image.height:
        raise ValueError('Incomplete depth payload')
    values = np.ndarray(
        (image.height, image.width), dtype=dtype, buffer=bytes(image.data),
        strides=(image.step, dtype.itemsize),
    ).astype(np.float32) * scale
    values[~np.isfinite(values) | (values <= 0)] = np.nan
    return values


def validate_images(rgb, depth, info):
    """Require matching image geometry, supported color and valid pinhole intrinsics."""
    dimensions = {(m.width, m.height) for m in (rgb, depth, info)}
    if len(dimensions) != 1 or rgb.width <= 0 or rgb.height <= 0:
        raise ValueError('RGB/depth/CameraInfo dimensions differ or are empty')
    if rgb.encoding not in ('rgb8', 'bgr8'):
        raise ValueError('Unsupported RGB encoding: ' + rgb.encoding)
    if rgb.step < rgb.width * 3 or len(rgb.data) < rgb.step * rgb.height:
        raise ValueError('Incomplete RGB payload')
    if not np.isfinite(info.k).all() or info.k[0] <= 0 or info.k[4] <= 0:
        raise ValueError('Invalid focal length')
    if not (rgb.header.frame_id == depth.header.frame_id == info.header.frame_id):
        raise ValueError('RGB-D messages use different optical frames')
