import math
import random
from itertools import permutations

import numpy as np
import pytest

from swarm import packet as pk
from swarm.agent import Agent, Config
from swarm.camera import Camera
from swarm.config import ROOT, load
from sim.walls import Wall, WallSensor, load_walls
from swarm.wall_map import WallMap, blocks
from swarm.formation import Plan, best_plan

CFG = Config(**load()['swarm'])  # tests your current settings


def test_packet_round_trip_and_corruption():
    plan = Plan(300, 41, {1: 2, 2: 0, 3: 1}, 60)
    raw = pk.Packet(pk.STATE, 2, 7, (1, 2, -3), pk.TRACK, True, plan, (21.5, -4.25, 0.1),
                    ((-256, 255, 31.5), (40, -7, 6.5))).encode()
    assert len(raw) == 57
    p = pk.decode(raw)
    assert (p.pos, p.seq, p.mode, p.aborted, p.plan) == ((1, 2, -3), 7, pk.TRACK, True, plan)
    assert p.walls == ((-256, 255, 31.5), (40, -7, 6.5))
    assert p.sighting == pytest.approx((21.5, -4.25, 0.1))
    for i in range(len(raw)):
        assert pk.decode(raw[:i] + bytes([raw[i] ^ 0x10]) + raw[i + 1:]) is None
    assert pk.decode(b'short') is None


def test_replayed_and_spoofed_role_packets_are_rejected():
    a = Agent(1, CFG)
    old = pk.Packet(pk.TARGET, 0, 5).encode()
    a.on_packet(old, 0)
    a.on_packet(pk.Packet(pk.TARGET, 0, 6, (9, 0, 0)).encode(), 1)
    a.on_packet(old, 2)
    a.on_packet(pk.Packet(pk.ABORT, 2, 9).encode(), 2)
    assert a.tracker.estimate(2)[0] > 5 and not a.aborted


def test_sequence_survives_restart():
    s = pk.Sequencer()
    now = 1.8e9
    last = [s.next(now + i * 0.1) for i in range(100)][-1]
    assert pk.Sequencer().next(now + 11) > last


def test_best_plan_is_least_travel():
    b = {1: math.radians(125), 2: math.radians(-115), 3: math.radians(5)}
    assert best_plan(b)[1:] == ({1: 1, 2: 2, 3: 0}, 0)


def test_plan_ranking_does_not_depend_on_order_heard():
    plans = [Plan(4, 90, {1: 0, 2: 1}, 3), Plan(5, 70, {1: 1, 2: 0}, 0),
             Plan(5, 70, {1: 0, 2: 1}, 0), Plan(5, 95, {1: 0, 2: 1}, 9)]
    winners = [max(p, key=Plan.rank) for p in permutations(plans)]
    assert all(w == winners[0] for w in winners) and winners[0].cost == 70


class World:
    """Point-mass drones with velocity lag, and a radio with loss and delay."""

    def __init__(self, loss=0.0, delay=0.05, seed=1, walls=()):
        self.walls, self.min_wall, self.clear = walls, 1e9, []
        self.rng = random.Random(seed)
        self.loss, self.delay = loss, delay
        self.agents = {i: Agent(i, CFG) for i in (1, 2, 3)}
        self.pos = {i: [0.0, 4.0 * i, 0.0] for i in self.agents}
        self.vel = {i: [0.0, 0.0, 0.0] for i in self.agents}
        self.t, self.k, self.seq, self.queue = 0.0, 0, 0, []
        self.target, self.tvel = [20.0, 0.0], [0.0, 0.0]
        self.dead, self.ground_on = set(), True
        self.away, self.min_home3d = {}, 1e9  # drones PX4 is flying home, and since when
        self.blind, self.errors = set(), []
        self.min_sep3d = self.min_standoff = 1e9
        self.sensor = WallSensor(load()['wall_sensor'])
        random.seed(seed)
        np.random.seed(seed)

    def send(self, sender, raw):
        for i in self.agents:
            if i != sender and self.rng.random() >= self.loss:
                self.queue.append((self.t + self.delay * self.rng.uniform(0.5, 1.5), i, raw))

    def abort(self):
        self.seq += 1
        self.send(0, pk.Packet(pk.ABORT, 0, self.seq).encode())

    def point(self):
        self.seq += 1
        self.send(0, pk.Packet(pk.TARGET, 0, self.seq, (*self.target, 0.0)).encode())

    def fly_home(self, i, dt):
        """What PX4 does by itself: climb, cross over above everyone, come down. After a
        program stops it took under a second to start, but its settings allow 5 s more."""
        since = self.away.setdefault(i, self.t)
        n, e, d = self.pos[i]
        away = math.hypot(n, e - 4.0 * i)
        if self.t - since < (6.0 if i in self.dead else 0.0):
            step = (0.0, 0.0, 0.0)
        elif away > 0.5:
            step = (0.0, 0.0, -3.0) if -d < 25 + 5 * i else (-8.0 * n / away, 8.0 * (4.0 * i - e) / away, 0.0)
        else:
            step = (0.0, 0.0, 1.5 if d < 0 else 0.0)
        self.vel[i] = list(step)
        self.pos[i] = [p + v * dt for p, v in zip(self.pos[i], step)]

    def run(self, seconds, dt=0.05):
        for _ in range(int(seconds / dt)):
            self.t += dt
            self.k += 1
            self.target = [p + v * dt for p, v in zip(self.target, self.tvel)]
            due = [q for q in self.queue if q[0] <= self.t]
            self.queue = [q for q in self.queue if q[0] > self.t]
            for _, i, raw in due:
                if i not in self.dead:
                    self.agents[i].on_packet(raw, self.t)
            self.seq += 1
            if self.ground_on and self.t < 3 and self.k % 4 == 0:  # point once, then silent
                self.send(0, pk.Packet(pk.TARGET, 0, self.seq, (*self.target, 0.0)).encode())
            for i, a in self.agents.items():
                if i in self.dead:
                    self.fly_home(i, dt)
                    continue
                box = (*self.target, -0.75)
                if self.k % 2 == 0 and i not in self.blind and self.rng.random() > 0.1 and \
                        not any(w.blocks(self.pos[i], box) for w in self.walls):
                    a.on_sighting(*(self.rng.gauss(x, 0.5) for x in self.target), self.t)
                if self.walls and self.k % 4 == 0:
                    a.on_wall_scan(self.pos[i], self.sensor.scan(self.pos[i], self.walls))
                vel, _ = a.tick(self.t, self.pos[i])
                if a.mode == pk.RETURN:
                    self.fly_home(i, dt)
                else:
                    self.away.pop(i, None)
                    for j in range(3):
                        self.vel[i][j] += (vel[j] - self.vel[i][j]) * dt / 0.4
                        self.pos[i][j] += self.vel[i][j] * dt
                if self.k % 2 == 0:
                    self.send(i, a.state_packet(self.seq, self.t, self.pos[i]))
            up = [i for i in self.agents if i not in self.dead and self.agents[i].mode == pk.TRACK]
            if self.walls and len(up) == 3:
                box = (*self.target, -0.75)
                self.clear.append(sum(not any(w.blocks(self.pos[i], box) for w in self.walls) for i in up))
                self.min_wall = min(w.distance(self.pos[i]) for w in self.walls for i in up) \
                    if self.min_wall > 1e8 else min(
                        self.min_wall, *(w.distance(self.pos[i]) for w in self.walls for i in up))
            self.errors += [math.dist(self.agents[i].tracker.estimate(self.t), self.target) for i in up]
            self.min_home3d = min([self.min_home3d, *(
                math.dist(self.pos[x], self.pos[y]) for x in up for y in self.away)])
            for x in up:
                self.min_standoff = min(self.min_standoff, math.dist(self.pos[x][:2], self.target))
                for y in up:
                    if x < y:
                        self.min_sep3d = min(self.min_sep3d, math.dist(self.pos[x], self.pos[y]))

    def largest_gap(self, ids=(1, 2, 3)):
        b = sorted(math.atan2(self.pos[i][1] - self.target[1], self.pos[i][0] - self.target[0])
                   for i in ids)
        gaps = [b[k + 1] - b[k] for k in range(len(b) - 1)] + [b[0] + 2 * math.pi - b[-1]]
        return math.degrees(max(gaps))


@pytest.mark.parametrize('loss', [0.0, 0.3])
@pytest.mark.parametrize('seed', [1, 2, 3])
def test_surrounds_and_follows_through_sharp_turns(loss, seed):
    w = World(loss=loss, seed=seed)
    w.run(35)
    assert w.largest_gap() < 130
    w.min_standoff = 1e9
    for v in ([3, 0], [0, 3], [-3, 0], [0, -3]):
        w.tvel = [float(x) for x in v]
        w.run(12)
        assert w.largest_gap() < 140
    assert w.min_sep3d > 2.5
    assert w.min_standoff > CFG.standoff - 1


@pytest.mark.parametrize('lost', [1, 2, 3])
def test_remaining_two_reform_when_a_drone_drops_out(lost):
    w = World(loss=0.1)
    w.run(35)
    w.dead.add(lost)
    w.run(20)
    assert w.largest_gap([i for i in (1, 2, 3) if i != lost]) < 195


@pytest.mark.parametrize('lost,when', [(1, 4), (3, 10), (2, 34)])  # the closest calls found
def test_the_others_keep_clear_of_a_drone_flying_home(lost, when):
    w = World(loss=0.1, seed=when, walls=load_walls())
    w.run(35)
    for second in range(when + 30):
        if second == when:
            w.dead.add(lost)
        leg = int(second * 3 / 40) % 4
        w.tvel = [float(x) for x in ((3, 0), (0, 3), (-3, 0), (0, -3))[leg]]
        w.run(1)
    assert w.min_home3d > CFG.min_sep - 0.5


def test_a_drone_that_reports_it_is_flying_home_is_given_room():
    a = Agent(1, CFG)
    a.on_packet(pk.Packet(pk.STATE, 3, 1, (-9.0, 0.0, 0.0)).encode(), 0)  # its take-off spot
    a.on_packet(pk.Packet(pk.STATE, 3, 2, (3.0, 0.0, -16.0), pk.RETURN).encode(), 5)
    north, east = a._avoid_leaving(5, (0.0, 0.0, -10.0), 4.0, 1.0)
    assert north < -2 and east == pytest.approx(1.0)  # backs off, still free to go round
    assert a._avoid_leaving(5, (-6.0, 0.0, -10.0), 0.0, 0.0)[0] > 2  # beside where it will land
    assert not a._active_peers(5)  # and it has no place in the plan


def test_ground_station_is_not_needed_after_pointing():
    w = World()
    w.run(3)
    w.ground_on = False
    w.tvel = [1.0, 0.0]
    w.run(90)
    assert {a.mode for a in w.agents.values()} == {pk.TRACK}


def test_all_drones_settle_on_the_same_plan():
    w = World(loss=0.3, walls=load_walls())
    w.run(35)
    same = 0
    w.tvel = [3.0, 0.0]
    for _ in range(200):
        w.run(0.1)
        same += len({repr(a.plan) for a in w.agents.values()}) == 1
    assert same > 180


def test_one_drone_hearing_the_operator_is_enough():
    w = World()
    first = pk.Packet(pk.TARGET, 0, 1, (*w.target, 0.0)).encode()
    w.ground_on = False
    w.agents[2].on_packet(first, 0)
    w.run(35)
    assert {a.mode for a in w.agents.values()} == {pk.TRACK}
    w.agents[3].on_packet(pk.Packet(pk.ABORT, 0, 99999).encode(), w.t)
    w.run(1)
    assert {a.mode for a in w.agents.values()} == {pk.RETURN}


def test_nobody_sees_the_vehicle_holds_then_returns():
    w = World()
    w.run(35)
    w.blind = {1, 2, 3}
    w.run(4)
    assert {a.mode for a in w.agents.values()} == {pk.HOLD}
    w.run(8)
    assert {a.mode for a in w.agents.values()} == {pk.RETURN}


def test_pointing_again_calls_back_drones_that_lost_the_vehicle():
    w = World(loss=0.1)
    w.run(35)
    w.blind = {1, 2, 3}
    w.run(14)
    assert {a.mode for a in w.agents.values()} == {pk.RETURN}
    w.blind = set()
    w.run(2)
    assert {a.mode for a in w.agents.values()} == {pk.RETURN}  # only the operator can
    for _ in range(15):
        w.point()
        w.run(0.2)
    w.run(25)
    assert {a.mode for a in w.agents.values()} == {pk.TRACK}
    assert w.largest_gap() < 140 and w.min_sep3d > 2.0


def test_pointing_again_never_undoes_an_abort_or_a_takeover():
    w = World()
    w.run(35)
    w.agents[1].mode = pk.RETURN  # as drone.py does when a pilot or PX4 takes over
    w.point()
    w.run(1)
    assert w.agents[1].mode == pk.RETURN and w.agents[2].mode == pk.TRACK
    w.blind = {1, 2, 3}
    w.run(12)
    w.abort()
    w.run(1)
    w.point()
    w.run(1)
    assert {a.mode for a in w.agents.values()} == {pk.RETURN}


def test_drones_stay_idle_until_operator_points_out_a_vehicle():
    a = Agent(1, CFG)
    a.on_sighting(20, 0, 0)
    a.tick(0, (0, 0, 0))
    assert a.mode == pk.IDLE


def test_one_seeing_drone_keeps_the_others_on_target():
    w = World(loss=0.3)
    w.run(35)
    w.blind = {1, 3}
    w.errors = []
    for v in ([3.0, 0.0], [0.0, 3.0]):
        w.tvel = v
        w.run(10)
    assert {a.mode for a in w.agents.values()} == {pk.TRACK}
    assert max(w.errors) < 3.5 and sum(w.errors) / len(w.errors) < 1.0
    assert w.largest_gap() < 140


def test_abort_is_latched_and_fence_holds():
    w = World()
    w.run(35)
    w.target = [CFG.fence_radius + 5, 0.0]
    w.run(5)
    assert {a.mode for a in w.agents.values()} == {pk.HOLD}
    w.abort()
    w.run(3)
    assert {a.mode for a in w.agents.values()} == {pk.RETURN}


SIZE = [4.0, 2.0, 1.5]


@pytest.mark.parametrize('north,east', [(15, 0), (0, 15), (-15, 0), (0, -15), (-10, 11)])
def test_camera_sees_box_only_when_aimed_at_it(north, east):
    cam, drone, box = Camera(load()['camera']), (north, east, -13.0), (0.0, 0.0, -0.75)
    cam.aim(drone, box, 10)
    assert cam.sees(drone, box, SIZE, 0.7)
    assert not cam.sees(drone, (3 * north, 3 * east, -0.75), SIZE, 0.7)  # behind it
    cam.yaw += math.pi / 3
    assert not cam.sees(drone, box, SIZE, 0.7)


def test_gimbal_speed_is_limited():
    cfg = load()['camera']
    cam = Camera(cfg)
    cam.aim((0, 0, -10), (-15, 1, 0), 0.1)
    assert math.degrees(abs(cam.yaw)) == pytest.approx(cfg['turn_speed_deg'] * 0.1)


def test_wall_blocks_only_views_that_cross_it():
    w = Wall(center=(10, 0), length=8, height=5, heading_deg=90)
    assert w.blocks((20, 0, -5), (0, 0, 0))
    assert not w.blocks((20, 0, -30), (0, 0, 0))   # over the top
    assert not w.blocks((20, 12, -5), (0, 12, 0))  # past the end
    assert w.gap((13, 0))[0] == pytest.approx(2.75)
    assert w.distance((10, 0, -9)) == pytest.approx(4)


def drive_route(walls, seed=1):
    w = World(loss=0.2, seed=seed, walls=walls)
    w.run(35)
    for v in ([3, 0], [0, 3], [-3, 0], [0, -3]):
        w.tvel = [float(x) for x in v]
        w.run(40 / 3)
    return w


@pytest.mark.parametrize('seed', [1, 2])
def test_walls_are_avoided_and_views_kept(seed):
    w = drive_route(load_walls(), seed)
    assert w.min_wall > 2.0
    assert w.min_sep3d > 2.0
    assert sum(c == 3 for c in w.clear) / len(w.clear) > 0.9
    assert min(w.clear) >= 1


def test_noisy_sightings_do_not_make_the_formation_dither():
    w = World(loss=0.1, walls=load_walls())
    w.run(35)
    w.tvel = [3.0, 0.0]
    changes, last = 0, None
    for _ in range(130):
        w.run(0.1)
        now = w.agents[1].plan
        changes, last = changes + (now != last), now
    assert changes <= 6


def test_drones_start_with_no_walls_and_find_them():
    w = World(loss=0.2, walls=load_walls())
    assert all(not a.walls.tops for a in w.agents.values())
    w.run(35)
    w.tvel = [3.0, 0.0]
    w.run(40 / 3)
    for a in w.agents.values():
        for n, e in a.walls.tops:  # nothing imagined
            assert min(real.gap((n + 0.5, e + 0.5))[0] for real in w.walls) < 1.5
    first = w.walls[0]
    for a in w.agents.values():
        tops = [top for (n, e), top in a.walls.tops.items() if first.gap((n + 0.5, e + 0.5))[0] < 1.5]
        assert len(tops) >= 12 and first.height - 1 <= max(tops) <= first.height + 1


def test_drone_code_never_reads_the_real_walls():
    for f in (ROOT / 'swarm').glob('*.py'):
        text = f.read_text()
        assert "['walls']" not in text and 'load_walls' not in text and 'import sim' not in text \
            and 'from sim' not in text, f.name


def test_a_wall_found_by_one_drone_reaches_the_others():
    a, b = Agent(1, CFG), Agent(2, CFG)
    hits = [10.0, 0.0, 5.0, 10.0, 0.0, 5.0, 10.0, 3.0, 5.0]  # the last one is seen only once
    a.on_wall_scan((0.0, 0.0, -10.0), hits)
    assert a.walls.tops == {(10, 0): 5.0}
    b.on_packet(a.state_packet(1, 0, (0.0, 0.0, -10.0)), 0)
    assert b.walls.tops == a.walls.tops


def test_ground_and_vehicle_are_not_walls():
    m, sensor = WallMap(), WallSensor(load()['wall_sensor'])
    for _ in range(20):
        m.add_scan((0, 0, -10), sensor.scan((0, 0, -10), [Wall((8, 0), 4, 1.5, 0, 2)]))
    assert not m.tops


def test_found_wall_blocks_only_views_that_cross_it():
    m = WallMap()
    m.add_heard([(10, e, 5.0) for e in range(-4, 4)])
    assert blocks(m.squares, (20, 0, -5), (0, 0, 0), 1)
    assert not blocks(m.squares, (20, 0, -30), (0, 0, 0), 1)
    assert not blocks(m.squares, (20, 12, -5), (0, 12, 0), 1)


@pytest.mark.parametrize('seed', [11, 13])
def test_unfamiliar_wall_layouts(seed):
    r, walls = random.Random(seed), []
    route = [p for d in range(41) for p in ((20 + d, 0), (60, d), (60 - d, 40), (20, 40 - d))]
    while len(walls) < 5:
        w = Wall((r.uniform(5, 75), r.uniform(-15, 55)), r.uniform(6, 20), r.uniform(3, 15), r.uniform(0, 180))
        if min(w.gap(p)[0] for p in route) > 3 and min(w.gap((0, 4 * i))[0] for i in (1, 2, 3)) > 5:
            walls.append(w)
    w = drive_route(walls, seed)
    assert w.min_wall > 2.0 and w.min_sep3d > 2.0
    assert sum(c == 3 for c in w.clear) / len(w.clear) > 0.9
