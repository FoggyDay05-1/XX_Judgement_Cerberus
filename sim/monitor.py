"""Writes what happened to swarm.csv, five times a second. report.py scores it."""
import csv
import math
import sys
import time

from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

from swarm import packet as pk
from swarm.camera import Camera
from swarm.config import load

from .walls import load_walls

DRONES = (1, 2, 3)
COLUMNS = ['t', 'box_n', 'box_e'] + [
    f'{name}{i}' for i in DRONES for name in (
        'mode', 'n', 'e', 'd',
        'sees',     # 1: whole box in frame with nothing in the way
        'own',      # 1: its camera reported a sighting in the last half second
        'error',    # metres between where it thinks the box is and where it is
        'to_wall',
        'plan')]    # number of the plan it is following


def share_found(wall, squares):
    """How much of a real wall's length is on a drone's map, 0 to 1."""
    steps = [k + 0.5 - wall.length / 2 for k in range(int(wall.length))]
    spots = [(wall.north + a * wall.c, wall.east + a * wall.s) for a in steps]
    return sum(any(math.dist(s, q[:2]) < 1.2 for q in squares) for s in spots) / len(spots)


class Monitor(Node):
    def __init__(self):
        super().__init__('monitor')
        cfg = load()
        self.size, self.walls = cfg['target']['size'], load_walls()
        self.camera = Camera(cfg['camera'])
        self.file = open(sys.argv[1], 'w', newline='')
        self.csv = csv.writer(self.file)
        # For each real wall, the share of it that at least one drone has found. Then the
        # number of squares on any map that are not near a real wall: false finds.
        self.csv.writerow(COLUMNS + [f'wall{k + 1}_found' for k in range(len(self.walls))] + ['false_squares'])
        self.maps, self.found, self.false = {}, [0.0] * len(self.walls), 0
        self.vehicle, self.state, self.sighted = None, {}, {}  # each with its arrival time
        self.t0 = time.monotonic()
        self.create_subscription(Float32MultiArray, '/sim/vehicle', self.on_vehicle, 5)
        for i in DRONES:
            self.create_subscription(
                Float32MultiArray, f'/drone_{i}/state',
                lambda m, i=i: self.state.__setitem__(i, (m.data, time.monotonic())), 5)
            self.create_subscription(
                Float32MultiArray, f'/camera_{i}/sighting',
                lambda m, i=i: self.sighted.__setitem__(i, time.monotonic()), 5)
            self.create_subscription(
                Float32MultiArray, f'/drone_{i}/wall_map',
                lambda m, i=i: self.on_map(i, m.data), 1)
        self.create_timer(0.2, self.tick)

    def on_vehicle(self, m):
        self.vehicle = (m.data, time.monotonic())

    def on_map(self, i, data):
        if len(data) == len(self.maps.get(i, ())):
            return  # nothing new
        self.maps[i] = data
        squares = [data[k:k + 3] for k in range(0, len(data), 3)]
        self.found = [max(f, share_found(w, squares)) for f, w in zip(self.found, self.walls)]
        self.false = max(self.false, sum(
            all(w.gap(q)[0] > 1.5 for w in self.walls) for q in squares))

    def tick(self):
        if self.vehicle is None:
            return
        now = time.monotonic()
        (n, e, vn, ve, heading), when = self.vehicle
        box = (n + vn * (now - when), e + ve * (now - when), -self.size[2] / 2)
        row = [round(now - self.t0, 2), round(box[0], 2), round(box[1], 2)]
        for i in DRONES:
            state, when = self.state.get(i, (None, -9))
            if now - when > 0.3:  # its program has stopped
                row += ['LOST'] + [''] * 8
                continue
            mode, self.camera.yaw, self.camera.pitch, *pos, bn, be, plan = state
            row += [pk.MODE_NAMES[int(mode)], *(round(x, 2) for x in pos),
                    int(self.camera.sees(pos, box, self.size, heading, self.walls)),
                    int(now - self.sighted.get(i, -9) < 0.5),
                    round(math.dist((bn, be), box[:2]), 2),
                    round(min((w.distance(pos) for w in self.walls), default=999), 2), int(plan)]
        self.csv.writerow(row + [round(f, 2) for f in self.found] + [self.false])
        self.file.flush()
