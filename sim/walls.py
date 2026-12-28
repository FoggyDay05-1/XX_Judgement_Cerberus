"""The real walls from config.yaml, and what a drone's wall sensor picks up of them.

The drones never read this file. They only get sensor hits, and build their own map from
them (swarm/wall_map.py).
"""
import math
import random
import sys

import numpy as np

from swarm.config import load

MAX_HEIGHT = 15.0  # drones return home at 30 m and above, so walls must stay well below


class Wall:
    def __init__(self, center, length, height, heading_deg=0.0, thickness=0.5):
        self.north, self.east = center
        self.length, self.height, self.thickness = length, height, thickness
        self.heading = math.radians(heading_deg)
        self.c, self.s = math.cos(self.heading), math.sin(self.heading)

    def _local(self, p):
        n, e = p[0] - self.north, p[1] - self.east
        return n * self.c + e * self.s, -n * self.s + e * self.c

    def gap(self, p):
        """Horizontal distance to the wall, and the (north, east) direction away from it."""
        a, b = self._local(p)
        da = math.copysign(max(abs(a) - self.length / 2, 0.0), a)
        db = math.copysign(max(abs(b) - self.thickness / 2, 0.0), b)
        d = math.hypot(da, db)
        if d < 1e-6:
            da, db, d = 0.0, math.copysign(1.0, b), 0.0
        k = math.hypot(da, db)
        da, db = da / k, db / k
        return d, (da * self.c - db * self.s, da * self.s + db * self.c)

    def distance(self, p):
        """Straight-line distance, counting height. p is north, east, down."""
        return math.hypot(self.gap(p)[0], max(-p[2] - self.height, 0.0))

    def blocks(self, p, q, margin=0.0):
        """True if the straight line p to q passes through the wall, grown by margin."""
        lo, hi = 0.0, 1.0
        half = (self.length / 2 + margin, self.thickness / 2 + margin)
        spans = [(x, y, -h, h) for x, y, h in zip(self._local(p), self._local(q), half)]
        spans.append((-p[2], -q[2], -1.0, self.height + margin))
        for x, y, low, high in spans:
            if abs(y - x) < 1e-9:
                if not low <= x <= high:
                    return False
                continue
            t0, t1 = sorted(((low - x) / (y - x), (high - x) / (y - x)))
            lo, hi = max(lo, t0), min(hi, t1)
            if lo > hi:
                return False
        return True


def load_walls():
    cfg = load()
    walls = [Wall(**w) for w in cfg['walls'] or []]
    for i, w in enumerate(walls, 1):
        if w.height > MAX_HEIGHT:
            sys.exit(f'config.yaml: wall {i} is {w.height} m high; the limit is {MAX_HEIGHT} m')
        if min(w.gap(h)[0] for h in cfg['take_off']) < 5:
            sys.exit(f'config.yaml: wall {i} is within 5 m of a take-off spot')
    return walls



class WallSensor:
    """Placeholder for a 3D laser scanner that is kept level: geometry only.

    Beams stop at the first thing they meet: a wall, the vehicle or the ground."""

    def __init__(self, cfg):
        self.range, self.step, self.error = cfg['range'], cfg['step_deg'], cfg['error']
        self.across = np.radians(np.arange(0, 360, self.step))
        low, high = cfg['down_up_deg']
        self.updown = np.radians(np.arange(low, high + 0.1, self.step))

    def scan(self, pos, walls):
        """Every hit as north, east, down from the drone, in one flat list."""
        turn = math.radians(random.uniform(0, self.step))  # so repeated scans fill the gaps
        across, updown = (a.ravel() for a in np.meshgrid(self.across + turn, self.updown))
        level = np.cos(updown)
        beams = np.stack([level * np.cos(across), level * np.sin(across), -np.sin(updown)], 1)
        with np.errstate(divide='ignore', invalid='ignore'):
            hit = np.where(beams[:, 2] > 0, -pos[2] / beams[:, 2], np.inf)  # the ground
            for w in walls:
                a, b = w._local(pos)
                da = beams[:, 0] * w.c + beams[:, 1] * w.s
                db = -beams[:, 0] * w.s + beams[:, 1] * w.c
                enter, leave = np.zeros(len(beams)), np.full(len(beams), np.inf)
                for x, dx, low, high in ((a, da, -w.length / 2, w.length / 2),
                                         (b, db, -w.thickness / 2, w.thickness / 2),
                                         (-pos[2], -beams[:, 2], 0.0, w.height)):
                    t0, t1 = (low - x) / dx, (high - x) / dx
                    enter = np.fmax(enter, np.minimum(t0, t1))
                    leave = np.fmin(leave, np.maximum(t0, t1))
                hit = np.where(enter <= leave, np.minimum(hit, enter), hit)
        ok = hit < self.range
        far = hit[ok] + np.random.normal(0.0, self.error, ok.sum())
        return (beams[ok] * far[:, None]).ravel().tolist()
