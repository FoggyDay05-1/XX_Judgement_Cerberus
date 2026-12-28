"""Fixed 57-byte radio packet. Small enough for one XBee 802.15.4 frame (about 100).

Encryption is left to the XBee (AES). The sequence number rejects replayed and
out-of-order packets; it is seeded from the clock so a rebooted sender is still
accepted, which means real hardware needs a roughly correct clock (GPS or RTC).
"""
import binascii
import struct
from dataclasses import dataclass

from .formation import TURNS, Plan

VERSION = 2
GROUND_ID = 0
# Packet types
STATE, TARGET, ABORT = 1, 2, 3  # TARGET: the operator points out the vehicle
# Drone modes
IDLE, TAKEOFF, TRACK, HOLD, RETURN = range(5)
MODE_NAMES = ['IDLE', 'TAKEOFF', 'TRACK', 'HOLD', 'RETURN']

_BODY = struct.Struct('<BBBBI3fHHBBhhB24s')
WALLS_PER_PACKET = 8  # map squares, 3 bytes each
SIZE = _BODY.size + 2
NO_SIGHTING = 255
_SEQ_EPOCH = 1767225600  # 2026-01-01 UTC
_SEQ_HZ = 20


@dataclass
class Packet:
    kind: int
    sender: int
    seq: int
    pos: tuple = (0.0, 0.0, 0.0)  # shared NED frame, metres
    mode: int = IDLE
    aborted: bool = False    # drones pass the operator's abort on to each other
    plan: Plan = Plan()      # the formation plan this drone is following
    sighting: tuple = None  # own camera only: (north, east, seconds ago)
    walls: tuple = ()       # map squares: (north, east, top), whole metres and half metres

    def encode(self):
        north = east = 0
        ago = NO_SIGHTING
        if self.sighting:  # sent as centimetres from the drone, and 20 ms steps
            n, e = (round((s - p) * 100) for s, p in zip(self.sighting[:2], self.pos))
            steps = round(self.sighting[2] * 50)
            if max(abs(n), abs(e)) < 32767 and 0 <= steps < NO_SIGHTING:
                north, east, ago = n, e, steps
        body = _BODY.pack(VERSION, self.kind, self.sender, self.mode | self.aborted << 7,
                          self.seq & 0xFFFFFFFF, *self.pos, self.plan.number, self.plan.cost,
                          _pack_slots(self.plan.slots), self.plan.turn % TURNS, north, east, ago,
                          _pack_walls(self.walls))
        return body + struct.pack('<H', binascii.crc_hqx(body, 0xFFFF))


def decode(raw):
    """Return a Packet, or None if the bytes are not a valid packet."""
    raw = bytes(raw)
    if len(raw) != SIZE:
        return None
    body = raw[:-2]
    if struct.unpack('<H', raw[-2:])[0] != binascii.crc_hqx(body, 0xFFFF):
        return None
    f = _BODY.unpack(body)
    if f[0] != VERSION or f[1] not in (STATE, TARGET, ABORT):
        return None
    mode = f[3] & 127
    if mode >= len(MODE_NAMES) or any(v != v or abs(v) > 1e6 for v in f[5:8]):
        return None
    sighting = None
    if f[14] != NO_SIGHTING:
        sighting = (f[5] + f[12] / 100, f[6] + f[13] / 100, f[14] / 50)
    return Packet(kind=f[1], sender=f[2], mode=mode, seq=f[4], pos=f[5:8], aborted=f[3] > 127,
                  plan=Plan(f[8], f[9], _unpack_slots(f[10]), f[11]), sighting=sighting,
                  walls=_unpack_walls(f[15]))


class Sequencer:
    def __init__(self):
        self.last = 0

    def next(self, wall_time):
        self.last = max(self.last + 1, int((wall_time - _SEQ_EPOCH) * _SEQ_HZ))
        return self.last


def _pack_slots(slots):  # 2 bits per drone, 3 = no slot
    code = 0xFF
    for drone, slot in slots.items():
        shift = 2 * (drone - 1)
        code = (code & ~(3 << shift)) | (slot << shift)
    return code


def _unpack_slots(code):
    out = {d: (code >> (2 * (d - 1))) & 3 for d in (1, 2, 3)}
    return {d: s for d, s in out.items() if s != 3}


def _pack_walls(squares):  # 9 bits north, 9 bits east, 6 bits height; all zero = none
    out = b''
    for n, e, top in squares[:WALLS_PER_PACKET]:
        out += ((n + 256) << 15 | (e + 256) << 6 | round(top * 2)).to_bytes(3, 'little')
    return out.ljust(3 * WALLS_PER_PACKET, b'\0')


def _unpack_walls(raw):
    codes = [int.from_bytes(raw[k:k + 3], 'little') for k in range(0, len(raw), 3)]
    return tuple(((c >> 15) - 256, (c >> 6 & 511) - 256, (c & 63) / 2) for c in codes if c & 63)
