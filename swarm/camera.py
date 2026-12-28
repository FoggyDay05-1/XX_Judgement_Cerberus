"""Placeholder gimbal camera: geometry only, no images, almost no compute.

The gimbal turns toward where the drone BELIEVES the vehicle is, at a limited
speed. The camera "sees" the vehicle if every corner of the real box is in frame.
Assumes a level, free-turning gimbal. sim/walls.py checks for blocked views.
"""
import math
from itertools import product

from .formation import clamp, wrap


def corners(centre, size, heading):
    c, s = math.cos(heading), math.sin(heading)
    for i, j, k in product((-0.5, 0.5), repeat=3):
        along, across = i * size[0], j * size[1]
        yield (centre[0] + along * c - across * s, centre[1] + along * s + across * c,
               centre[2] + k * size[2])


class Camera:
    def __init__(self, cfg):
        self.half_w = math.tan(math.radians(cfg['view_width_deg']) / 2)
        self.half_h = self.half_w / cfg['aspect']
        self.turn = math.radians(cfg['turn_speed_deg'])
        self.pitch_range = [math.radians(a) for a in cfg['pitch_range_deg']]
        self.yaw = self.pitch = 0.0  # compass direction, and up (+) or down (-)

    def aim(self, camera, point, dt):
        """Turn toward `point` for `dt` seconds. Positions are north, east, down."""
        n, e, d = (p - c for p, c in zip(point, camera))
        pitch = clamp(math.atan2(-d, math.hypot(n, e)), *self.pitch_range)
        step = self.turn * dt
        self.yaw = wrap(self.yaw + clamp(wrap(math.atan2(e, n) - self.yaw), -step, step))
        self.pitch += clamp(pitch - self.pitch, -step, step)

    def sees(self, camera, box_centre, box_size, box_heading, walls=()):
        """True if the whole box is in the picture and no wall hides any corner."""
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        for corner in corners(box_centre, box_size, box_heading):
            n, e, d = (p - c for p, c in zip(corner, camera))
            level = n * cy + e * sy
            forward = level * cp - d * sp
            right = e * cy - n * sy
            up = -d * cp - level * sp
            if (forward <= 0 or abs(right) > self.half_w * forward
                    or abs(up) > self.half_h * forward
                    or any(w.blocks(camera, corner) for w in walls)):
                return False
        return True
