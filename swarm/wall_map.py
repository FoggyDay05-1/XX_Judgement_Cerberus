"""The walls a drone has found so far. The map starts empty: nobody tells the drones.

The ground is divided into 1 m squares. When the wall sensor hits something in a square, the
map remembers how high it reaches. Drones radio their squares to each other a few at a time,
so a wall found by one is soon known to all, and stays known if that drone is lost.
"""
import math

import numpy as np

LOWEST = 2.0     # ignore hits lower than this: the ground, and the vehicle
MIN_HITS = 2     # one odd reading is not a wall
STEP = 0.5       # heights are rounded up to this
MAX_TOP = 31.5   # the highest the radio packet can describe
REACH = 256      # squares from the origin the radio packet can describe


class WallMap:
    def __init__(self):
        self.tops = {}      # (north, east) square -> height of its top
        self.hits = {}      # square -> (number of hits, highest hit)
        self.fresh = []     # own finds not yet sent
        self.turn = 0       # where we are in repeating the rest
        self._squares = np.empty((0, 3))  # the same map as rows: centre north, east, top

    def _raise(self, square, top):
        """Remember a square. True if that is news."""
        if top <= self.tops.get(square, 0.0):
            return False
        self.tops[square] = top
        self._squares = None
        return True

    def add_scan(self, pos, offsets):
        """Hits from this drone's own sensor: north, east, down from `pos`, one after another."""
        points = np.asarray(offsets, dtype=float).reshape(-1, 3) + pos
        for n, e, d in points[points[:, 2] < -LOWEST].tolist():
            square = math.floor(n), math.floor(e)
            if not all(-REACH <= x < REACH for x in square):
                continue
            count, high = self.hits.get(square, (0, 0.0))
            count, high = self.hits[square] = count + 1, max(high, -d)
            if count >= MIN_HITS and self._raise(square, min(MAX_TOP, math.ceil(high / STEP) * STEP)):
                if square not in self.fresh:
                    self.fresh.append(square)

    def add_heard(self, squares):
        """Squares another drone sent: (north, east, top)."""
        for n, e, top in squares:
            self._raise((n, e), top)

    def to_send(self, count):
        """New finds first, then the whole map over and over in case some were missed."""
        picked, self.fresh = self.fresh[:count], self.fresh[count:]
        known = list(self.tops)
        for _ in range(min(count - len(picked), len(known))):
            self.turn = (self.turn + 1) % len(known)
            picked.append(known[self.turn])
        return [(*square, self.tops[square]) for square in picked]

    @property
    def squares(self):
        if self._squares is None:
            self._squares = np.array([(n + 0.5, e + 0.5, top) for (n, e), top in self.tops.items()])
        return self._squares

    def near(self, p, reach):
        """Squares within `reach` of a point, ignoring height."""
        s = self.squares
        return s[np.hypot(s[:, 0] - p[0], s[:, 1] - p[1]) < reach]

    def highest(self, spots):
        """Top of the highest square close to any of the spots: [(point, reach), ...]"""
        return max((self.near(p, reach)[:, 2].max(initial=0.0) for p, reach in spots))

    def gaps(self, pos, reach, above):
        """Nearby squares the drone is not yet `above` metres over, nearest first, as
        (distance, direction north, direction east) with the direction pointing away."""
        s = self.near(pos, reach)
        s = s[s[:, 2] + above > -pos[2]]
        out = []
        for n, e, _ in s.tolist():
            dn, de = pos[0] - n, pos[1] - e
            centre = math.hypot(dn, de) or 1e-6
            edge = math.hypot(max(abs(dn) - 0.5, 0.0), max(abs(de) - 0.5, 0.0))
            out.append((edge, dn / centre, de / centre))
        return sorted(out)


def blocks(squares, p, q, margin):
    """Would these squares, grown by margin, hide q from p? Slightly cautious."""
    dn, de = q[0] - p[0], q[1] - p[1]
    length = math.hypot(dn, de) or 1e-6
    along = ((squares[:, 0] - p[0]) * dn + (squares[:, 1] - p[1]) * de) / length ** 2
    along = np.clip(along, 0.0, 1.0)
    aside = np.hypot(p[0] + along * dn - squares[:, 0], p[1] + along * de - squares[:, 1])
    reach = 0.5 + margin
    height = -p[2] + (p[2] - q[2]) * np.clip(along + reach / length, 0.0, 1.0)
    return bool(np.any((aside < reach) & (height < squares[:, 2] + margin)))
