# Copyright 2026 xiami
# SPDX-License-Identifier: Apache-2.0

"""Timestamp-aware joint-state association."""
from collections import deque

from .camera_interface import stamp_seconds


class RobotStateBuffer:
    """Keep a bounded history and reject states outside the allowed time difference."""

    def __init__(self, capacity=200):
        """Initialize the bounded state history."""
        self.states = deque(maxlen=capacity)

    def add(self, message):
        """Record one timestamped state, clearing history on a clock reset."""
        if self.states and stamp_seconds(message.header.stamp) < stamp_seconds(
            self.states[-1].header.stamp
        ):
            self.states.clear()
        self.states.append(message)

    def nearest(self, stamp, tolerance):
        """Return the nearest state and signed time difference, or None."""
        if not self.states:
            return None
        reference = stamp_seconds(stamp)
        state = min(self.states, key=lambda m: abs(stamp_seconds(m.header.stamp) - reference))
        delta = stamp_seconds(state.header.stamp) - reference
        return (state, delta) if abs(delta) <= tolerance else None
