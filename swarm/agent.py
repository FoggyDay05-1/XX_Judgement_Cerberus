"""The brain that runs on board each drone. All three are identical and equal.

No ROS here: radio packets, camera sightings, wall sensor hits and own position go in, a
velocity comes out.
Nothing is computed on the ground, so a drone needs only its own computer and the radio.
"""
import math
import random
from dataclasses import dataclass

from . import packet as pk
from .formation import Plan, best_plan, clamp, clamp_norm, plan_cost, wrap
from .tracker import Tracker
from .wall_map import WallMap, blocks


MAX_ORBIT_STEP = math.radians(35)  # how far round the circle to aim at once
CLIMB_AWAY = 15.0  # seconds to stay clear of where a drone went silent. PX4 needs about 7


@dataclass
class Config:
    """The `swarm` section of config.yaml, where each setting is explained."""
    radius: float
    standoff: float
    base_alt: float
    alt_step: float
    min_sep: float
    max_speed: float
    max_climb: float
    kp: float
    peer_timeout: float
    target_timeout: float
    return_timeout: float
    fence_radius: float
    sighting_error: float
    wall_clearance: float

class Agent:
    def __init__(self, drone_id, cfg):
        self.id = drone_id
        self.cfg = cfg
        self.walls = WallMap()  # empty: walls are found in flight
        self.mode = pk.IDLE
        self.altitude = self.cfg.base_alt + (drone_id - 1) * self.cfg.alt_step
        self.peers = {}        # id -> (Packet, receive time)
        self.homes = {}        # id -> where that drone took off, and will land
        self.tracker = Tracker()
        self.cued = False      # stays idle until the operator points out a vehicle
        self.sighting = None   # newest own sighting not yet sent: (north, east, time)
        self.last_seq = {}
        self.aborted = False
        self.recallable = False  # flying home only because nobody saw the vehicle
        self.climbed = False
        self.plan = Plan()
        self.next_think = 0.0  # when to look for a better plan again
        self.steady_vel = (0.0, 0.0)  # smoothed vehicle speed, for planning ahead

    def on_packet(self, raw, now):
        p = pk.decode(raw)
        if p is None or p.sender == self.id or p.seq <= self.last_seq.get(p.sender, -1):
            return
        if (p.kind == pk.STATE) == (p.sender == pk.GROUND_ID):
            return  # only drones send STATE, only the ground station sends the rest
        self.last_seq[p.sender] = p.seq
        if p.sender == pk.GROUND_ID:
            if p.kind == pk.ABORT:
                self.aborted = True
            elif p.kind == pk.TARGET:
                self._on_cue(p.pos[:2], now)
                if self.recallable and not self.aborted:  # pointed out again: rejoin
                    self.mode, self.climbed, self.recallable = pk.TAKEOFF, False, False
        elif p.sender in (1, 2, 3):
            self.peers[p.sender] = (p, now)
            if p.mode == pk.IDLE:
                self.homes.setdefault(p.sender, p.pos)
            self.aborted |= p.aborted
            self.walls.add_heard(p.walls)
            if p.sighting:
                n, e, ago = p.sighting
                if self.cued:
                    self.tracker.update((n, e), now - ago, self.cfg.sighting_error)
                else:  # missed the operator's message, but a teammate heard it
                    self._on_cue((n, e), now)

    def _on_cue(self, pos, now):
        """The operator pointed at a vehicle. Start over if it is not the one we follow."""
        guess = self.tracker.estimate(now)
        if (guess is None or self.tracker.age(now) > self.cfg.target_timeout
                or math.dist(guess, pos) > 10.0):
            self.tracker.reset(pos, now)
        else:
            self.tracker.update(pos, now, 1.0)
        self.cued = True

    def on_sighting(self, north, east, now):
        """This drone's own camera found the vehicle."""
        if self.cued:
            self.tracker.update((north, east), now, self.cfg.sighting_error)
            self.sighting = (north, east, now)

    def on_wall_scan(self, pos, offsets):
        """This drone's wall sensor: hits as seen from `pos`, where it was at the time."""
        self.walls.add_scan(pos, offsets)

    def _active_peers(self, now):
        """Drones heard from lately that are part of the formation."""
        return {i: p for i, (p, t) in self.peers.items()
                if now - t < self.cfg.peer_timeout and p.mode in (pk.TRACK, pk.HOLD)}

    def _leaving(self, now):
        """Spots to stay beside, whatever the height: where each drone that is flying home
        is, or was last heard, and where it will land. PX4 takes it straight up, across
        above everyone, then down."""
        spots = []
        for i, (p, t) in self.peers.items():
            silent = now - t >= self.cfg.peer_timeout
            if p.mode == pk.IDLE or (p.mode != pk.RETURN and not silent):
                continue
            if now - t < CLIMB_AWAY:
                spots.append(p.pos)
            if i in self.homes:
                spots.append(self.homes[i])
        return spots

    def _update_mode(self, now, pos):
        c = self.cfg
        if self.mode == pk.RETURN:
            return  # latched: PX4 is flying it home
        if self.aborted:
            self.mode = pk.RETURN if self.mode != pk.IDLE else pk.IDLE
            return
        if not self.cued:
            return
        age = self.tracker.age(now)
        if self.mode == pk.IDLE:
            if age < c.target_timeout:
                self.mode = pk.TAKEOFF
            return
        if age > c.return_timeout:
            self.mode, self.recallable = pk.RETURN, True
            return
        if not self.climbed:
            self.climbed = -pos[2] > self.altitude - 1.0
            self.mode = pk.TAKEOFF
            return
        inside = math.hypot(*self.tracker.estimate(now)) <= c.fence_radius
        self.mode = pk.TRACK if age < c.target_timeout and inside else pk.HOLD

    def tick(self, now, pos):
        """Decide the next move. Returns (velocity north/east/down, heading or None)."""
        c = self.cfg
        self._update_mode(now, pos)
        if self.mode in (pk.IDLE, pk.RETURN):
            self.plan = Plan()
            return (0.0, 0.0, 0.0), None
        peers = self._active_peers(now)
        lift = self._wall_lift(now, pos, peers)
        climb = clamp(-self.altitude - lift - pos[2], -c.max_climb, c.max_climb)  # down is +
        if self.mode != pk.TRACK:
            vx, vy = self._repel(pos, peers) if self.mode == pk.HOLD else (0.0, 0.0)
            if self.mode == pk.HOLD:
                vx, vy = self._avoid_leaving(now, pos, vx, vy)
            vx, vy = self._avoid_walls(pos, vx, vy)
            return (vx, vy, climb), None

        tx, ty = self.tracker.estimate(now)
        tvx, tvy = self.tracker.vel
        self.steady_vel = tuple(s + 0.04 * (v - s)  # settles in about a second
                                for s, v in zip(self.steady_vel, (tvx, tvy)))
        rx, ry = pos[0] - tx, pos[1] - ty
        dist = math.hypot(rx, ry)
        bearing = math.atan2(ry, rx)
        self._agree_on_plan(now, peers, (tx, ty), bearing, lift)

        goal = self.plan.bearing(self.id)
        if goal is None:  # not in the plan yet: stay on this side
            goal = bearing
        # Travel around the target, not over it.
        step = clamp(wrap(goal - bearing), -MAX_ORBIT_STEP, MAX_ORBIT_STEP)
        gx = tx + c.radius * math.cos(bearing + step)
        gy = ty + c.radius * math.sin(bearing + step)
        vx = tvx + c.kp * (gx - pos[0])
        vy = tvy + c.kp * (gy - pos[1])
        if dist < c.standoff:
            push = 2.0 * (c.standoff - dist)
            vx += push * math.cos(bearing)
            vy += push * math.sin(bearing)
        ax, ay = self._repel(pos, peers)
        vx, vy = clamp_norm(vx + ax, vy + ay, c.max_speed)
        vx, vy = self._avoid_leaving(now, pos, vx, vy)
        vx, vy = self._avoid_walls(pos, vx, vy)
        return (vx, vy, climb), math.atan2(-ry, -rx)

    def _repel(self, pos, peers):
        vx = vy = 0.0
        for i, p in peers.items():
            dx, dy = pos[0] - p.pos[0], pos[1] - p.pos[1]
            d = math.hypot(dx, dy)
            if d >= self.cfg.min_sep:
                continue
            if d < 0.1:
                dx, dy, d = (1.0 if self.id > i else -1.0), 0.0, 1.0
            k = (self.cfg.min_sep - d) / d
            vx, vy = vx + k * dx, vy + k * dy
        return vx, vy

    def _wall_lift(self, now, pos, peers):
        """Extra height to clear nearby walls. Drones share what they find, so they work
        out the same lift, climb together and keep their height spacing."""
        c = self.cfg
        spots = [(p, 12.0) for p in (pos, *(peer.pos for peer in peers.values()))]
        target = self.tracker.estimate(now)
        if target:
            spots.append((target, c.radius + 10.0))
        top = self.walls.highest(spots)
        return max(0.0, top + c.wall_clearance - c.base_alt)

    def _avoid_leaving(self, now, pos, vx, vy):
        """Slow down toward a drone that is flying home, then keep min_sep beside it."""
        for spot in self._leaving(now):
            dn, de = pos[0] - spot[0], pos[1] - spot[1]
            d = math.hypot(dn, de) or 1e-6
            change = max(0.0, -0.8 * (d - self.cfg.min_sep) - (vx * dn + vy * de) / d)
            vx, vy = vx + change * dn / d, vy + change * de / d
        return vx, vy

    def _avoid_walls(self, pos, vx, vy):
        """Slow down toward any wall this drone is not yet above, then keep off it."""
        clear = self.cfg.wall_clearance
        for d, n, e in self.walls.gaps(pos, 15.0, clear * 0.6):
            outward = vx * n + vy * e
            change = max(0.0, -0.8 * (d - clear) - outward)
            vx, vy = vx + change * n, vy + change * e
        return vx, vy

    def _view_penalty(self, target, lift):
        """Cost of watching from a given side: is it blocked now, or in 2 or 4 seconds?"""
        c, vel = self.cfg, self.steady_vel
        near = self.walls.near(target, c.radius + 5 * c.max_speed)

        def penalty(drone, bearing):
            down = -(c.base_alt + (drone - 1) * c.alt_step + lift)
            blocked = 0
            for ahead in (0, 2, 4):
                n, e = (x + v * ahead for x, v in zip(target, vel))
                spot = (n + c.radius * math.cos(bearing), e + c.radius * math.sin(bearing), down)
                blocked += blocks(near, spot, (n, e, -0.3), 1.0)
            return 4.0 * blocked / 3
        return penalty if len(near) else None

    def _agree_on_plan(self, now, peers, target, own_bearing, lift):
        """Follow the highest-ranking plan heard; propose a new one if clearly better.
        See formation.py for why this always settles without a leader."""
        heard = max([self.plan, *(p.plan for p in peers.values())], key=Plan.rank)
        members = {self.id, *peers}
        if heard != self.plan:
            self.plan = heard
            self.next_think = now + 1.0  # give a new plan time before judging it
        if now < self.next_think and set(self.plan.slots) == members:
            return
        self.next_think = now + random.uniform(0.4, 0.6)  # so they rarely propose at once
        bearings = {i: math.atan2(p.pos[1] - target[1], p.pos[0] - target[0])
                    for i, p in peers.items()}
        bearings[self.id] = own_bearing
        penalty = self._view_penalty(target, lift)
        cost, slots, turn = best_plan(bearings, penalty)
        if (set(self.plan.slots) != members
                or cost + 0.5 < plan_cost(self.plan.slots, self.plan.turn, bearings, penalty)):
            self.plan = Plan(self.plan.number + 1, min(int(cost * 100), 65535), slots, turn)
            self.next_think = now + 1.0

    def state_packet(self, seq, now, pos):
        sighting, self.sighting = self.sighting, None  # send each one once
        if sighting:
            sighting = (*sighting[:2], now - sighting[2])
        return pk.Packet(pk.STATE, self.id, seq, tuple(pos), self.mode,
                         self.aborted, self.plan, sighting,
                         self.walls.to_send(pk.WALLS_PER_PACKET)).encode()
