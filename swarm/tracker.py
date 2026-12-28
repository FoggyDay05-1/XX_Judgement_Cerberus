"""Estimates where the vehicle is and how it moves, from camera sightings.

A small Kalman filter. Each drone runs its own and feeds it every sighting it hears
of: its own, and the raw ones other drones send. Raw sightings are shared rather than
finished estimates, so no drone's opinion gets counted twice.
"""
import math

TURNING = 3.0  # how sharply the vehicle may change speed or direction, m/s^2


class Tracker:
    def __init__(self):
        self.pos = None
        self.vel = (0.0, 0.0)
        self.time = 0.0        # the estimate is for this moment
        self.last_seen = None  # when the newest sighting was made
        self.var = (0.0, 0.0, 0.0)  # uncertainty: position, both, velocity

    def age(self, now):
        return math.inf if self.last_seen is None else now - self.last_seen

    def reset(self, pos, now, error=1.0):
        self.pos, self.vel, self.time, self.last_seen = tuple(pos), (0.0, 0.0), now, now
        self.var = (error ** 2, 0.0, 9.0)

    def update(self, pos, seen_at, error):
        """Add a sighting made at `seen_at` with a typical error in metres."""
        dt = max(0.0, seen_at - self.time)
        a, b, c = self.var
        q = TURNING ** 2 * dt
        a, b, c = (a + 2 * dt * b + dt * dt * c + q * dt * dt / 3,
                   b + dt * c + q * dt / 2, c + q)
        late = max(0.0, self.time - seen_at)  # arrived after a newer one: bring it up to date
        k_pos, k_vel = a / (a + error ** 2), b / (a + error ** 2)
        new_pos, new_vel = [], []
        for p, v, z in zip(self.pos, self.vel, pos):
            miss = z + v * late - (p + v * dt)
            new_pos.append(p + v * dt + k_pos * miss)
            new_vel.append(v + k_vel * miss)
        self.pos, self.vel = tuple(new_pos), tuple(new_vel)
        self.var = (a * (1 - k_pos), b * (1 - k_pos), c - k_vel * b)
        self.time = max(self.time, seen_at)
        self.last_seen = max(self.last_seen, seen_at)

    def estimate(self, now):
        """(north, east) now, or None before the first sighting."""
        if self.pos is None:
            return None
        return tuple(p + v * (now - self.time) for p, v in zip(self.pos, self.vel))
