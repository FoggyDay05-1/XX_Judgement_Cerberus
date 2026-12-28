"""Prints a short score for a run: python3 -m sim.report [swarm.csv]"""
import csv
import math
import sys
from itertools import combinations


def load_rows(path):
    """One entry per moment: time, box position, and the drones in formation."""
    rows = []
    with open(path) as f:
        for r in csv.DictReader(f):
            drones = {i: {k: float(r[k + i]) for k in ('n', 'e', 'd', 'sees', 'own', 'error', 'to_wall', 'plan')}
                      for i in '123' if r['mode' + i] == 'TRACK'}
            rows.append((float(r['t']), (float(r['box_n']), float(r['box_e'])), drones))
    return rows


def largest_gap(box, drones):
    """Biggest angle around the box with no drone in it, in degrees."""
    b = sorted(math.degrees(math.atan2(d['e'] - box[1], d['n'] - box[0])) for d in drones)
    return max([q - p for p, q in zip(b, b[1:])] + [b[0] + 360 - b[-1]])


def score(name, rows, count, ideal):
    rows = [r for r in rows if r[0] > rows[0][0] + 6]  # allow time to move into place
    if not rows:
        return
    seeing = [sum(d['sees'] for d in drones.values()) for _, _, drones in rows]
    print(f'{name}, {len(rows)} samples:')
    print(f'  whole box in all {count} cameras  {sum(s == count for s in seeing) / len(rows):.1%} of the time')
    print(f'  whole box in at least one     {sum(s > 0 for s in seeing) / len(rows):.1%}')
    agree = sum(len({d['plan'] for d in drones.values()}) == 1 for _, _, drones in rows)
    print(f'  all following the same plan   {agree / len(rows):.1%}')
    print(f'  largest view gap              {max(largest_gap(b, d.values()) for _, b, d in rows):.0f} deg (ideal {ideal})')


def walls_found(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    for k in [k for k in rows[0] if k.endswith('_found')]:
        first = next((float(r['t']) for r in rows if float(r[k]) > 0), None)
        when = 'not found' if first is None else f'first seen at {first:.0f} s, {float(rows[-1][k]):.0%} of its length mapped'
        print(f"{k.split('_')[0].replace('wall', 'wall ')}: {when}")
    if 'false_squares' in rows[0]:
        print(f"map squares where there is no wall: {rows[-1]['false_squares']}")


def main(path):
    rows = load_rows(path)
    joined = {i for _, _, drones in rows for i in drones}
    if len(joined) < 3:
        print(f'WARNING: only {len(joined)} of 3 drones joined the formation. '
              'Look for WARN in logs/latest/drone_*.log')
    three = [k for k, r in enumerate(rows) if len(r[2]) == 3]
    if three:
        score('3 drones', [rows[k] for k in three], 3, 120)
        after = [r for r in rows[three[-1]:] if len(r[2]) == 2]
        if after:
            score('2 drones', after, 2, 180)
        rows = rows[three[0]:]  # leave out take-off, when they start side by side
    seen = [d for _, _, drones in rows for d in drones.values()]
    for own, label in ((1, 'own camera working'), (0, 'relying on the others')):
        errors = [d['error'] for d in seen if d['own'] == own]
        if errors:
            print(f'position error, {label}: average {sum(errors) / len(errors):.2f} m, '
                  f'worst {max(errors):.2f} m')
    if seen:
        apart = [math.dist([a[k] for k in 'ned'], [b[k] for k in 'ned'])
                 for _, _, drones in rows for a, b in combinations(drones.values(), 2)]
        to_box = [math.dist((d['n'], d['e']), box) for _, box, drones in rows for d in drones.values()]
        print(f"closest: two drones {min(apart, default=math.inf):.1f} m, box {min(to_box):.1f} m, "
              f"wall {min(d['to_wall'] for d in seen):.1f} m")
    walls_found(path)


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else 'logs/latest/swarm.csv')
