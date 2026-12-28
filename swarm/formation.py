"""Who watches from which side, and how equal drones settle on one answer.

There is no leader. Every drone runs this same code:
  1. Each works out the best plan from what it knows (best_plan).
  2. A drone that finds a clearly better one numbers it one higher and radios it.
  3. Everyone, including the proposer, follows the plan that ranks highest: the newest
     number, then the lowest cost, then a fixed tie-break on the plan itself.
Rule 3 gives the same answer on every drone once they have heard the same packets, in any
order, so they always settle. No drone number is favoured, and any drone can be lost.
"""
import math
from itertools import permutations
from typing import NamedTuple

TURNS = 64  # the formation can be rotated in steps of 360/64 degrees


class Plan(NamedTuple):
    number: int = 0   # goes up by one with each new proposal
    cost: int = 0     # hundredths; lower is better
    slots: dict = {}  # drone -> slot
    turn: int = 0     # rotation of the whole formation, in steps

    def rank(self):
        return self.number, -self.cost, sorted(self.slots.items()), self.turn

    def bearing(self, drone):
        """Compass bearing from the target where this drone should be, or None."""
        if drone in self.slots:
            return slot_bearing(self.slots[drone], len(self.slots), self.turn)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(x, low, high):
    return max(low, min(high, x))


def clamp_norm(x, y, limit):
    n = math.hypot(x, y)
    return (x, y) if n <= limit else (x * limit / n, y * limit / n)


def slot_bearing(slot, n, turn=0):
    """Slots move with the target but do not swing round when it turns."""
    return wrap(2 * math.pi * (turn / TURNS + slot / n))


def plan_cost(slots, turn, bearings, penalty=None):
    """Travel needed, plus any penalty for bad spots, plus a mild pull to turn = 0.

    bearings: {drone: its bearing from the target now}
    penalty:  function (drone, bearing) -> cost of a bad spot, such as a blocked view
    """
    n = len(slots)
    lean = wrap(2 * math.pi * turn / TURNS * n) / n  # turning by one whole slot is no turn
    total = 0.3 * lean ** 2
    for d, slot in slots.items():
        b = slot_bearing(slot, n, turn)
        total += wrap(b - bearings[d]) ** 2 + (penalty(d, b) if penalty else 0.0)
    return total


def best_plan(bearings, penalty=None):
    """Try every arrangement: (cost, slots, turn). Never rotated if there is no penalty."""
    ids = sorted(bearings)
    n = len(ids)
    if penalty:
        seen, slow = {}, penalty

        def penalty(d, b):  # the same spot comes up in many arrangements
            key = d, round(b, 6)
            if key not in seen:
                seen[key] = slow(d, b)
            return seen[key]
    turns = range(math.ceil(TURNS / n)) if penalty else (0,)
    options = ((dict(zip(ids, p)), t) for p in permutations(range(n)) for t in turns)
    return min(((plan_cost(s, t, bearings, penalty), s, t) for s, t in options),
               key=lambda o: o[0])
