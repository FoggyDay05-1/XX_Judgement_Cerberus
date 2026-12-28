"""Draws a flight as an animated map: python3 -m sim.picture [swarm.csv] [out.svg]

The result is a plain SVG file: it plays in any browser and in a GitHub README.
"""
import csv
import math
import sys

from swarm.config import load

COLOURS = {'1': '#257de0', '2': '#f47230', '3': '#00b894'}
INK, MUTED, GRID, WALL = '#191919', '#666666', '#ececec', '#555555'
WIDTH, SPEED_UP, STEP = 760, 3, 0.4  # pixels, times faster than life, seconds per frame


def read(path):
    """From just before all three are in formation, until they are told to go home."""
    with open(path) as f:
        rows = list(csv.DictReader(f))
    flying = [k for k, r in enumerate(rows) if any(r[f'mode{i}'] == 'TRACK' for i in '123')]
    rows = rows[max(0, flying[0] - 5):flying[-1] + 1]
    keep, last = [], -math.inf
    for r in rows:
        if float(r['t']) - last >= STEP - 0.05:
            keep.append(r)
            last = float(r['t'])
    return keep


def draw(rows, cfg):
    tracks = {i: [(float(r['e' + i]), float(r['n' + i])) if r['n' + i] else None for r in rows]
              for i in '123'}
    box = [(float(r['box_e']), float(r['box_n'])) for r in rows]
    points = [p for t in (*tracks.values(), box) for p in t if p]
    left, right = min(p[0] for p in points) - 9, max(p[0] for p in points) + 9
    low, high = min(p[1] for p in points) - 7, max(p[1] for p in points) + 7
    k = WIDTH / (right - left)
    top = 64
    height = round((high - low) * k) + top + 34

    def xy(p):  # east goes right, north goes up
        return round((p[0] - left) * k, 1), round((high - p[1]) * k + top, 1)

    seconds = (float(rows[-1]['t']) - float(rows[0]['t'])) / SPEED_UP

    def moving(name, values):
        return (f'<animate attributeName="{name}" dur="{seconds:.1f}s" repeatCount="indefinite" '
                f'values="{";".join(str(v) for v in values)}"/>')

    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {WIDTH} {height}" '
           f'font-family="Helvetica, Arial, sans-serif" role="img" '
           f'aria-label="Map of three drones surrounding a moving vehicle">',
           f'<rect width="{WIDTH}" height="{height}" fill="#ffffff"/>',
           f'<text x="16" y="27" font-size="17" font-weight="bold" fill="{INK}">'
           'Cerberus Mk2: three equal drones keep a moving vehicle in view</text>',
           f'<text x="16" y="48" font-size="13" fill="{MUTED}">Recorded simulation flight, seen from '
           f'above, {SPEED_UP}x speed. Walls darken as the drones find them. A drone fades if lost.</text>']
    for g in range(math.ceil(left / 10) * 10, int(right) + 1, 10):
        x = xy((g, 0))[0]
        out.append(f'<path d="M{x} {top}V{height - 34}" stroke="{GRID}"/>')
    for g in range(math.ceil(low / 10) * 10, int(high) + 1, 10):
        y = xy((0, g))[1]
        out.append(f'<path d="M0 {y}H{WIDTH}" stroke="{GRID}"/>')

    for number, w in enumerate(cfg['walls'] or [], 1):
        found = [0.2 + 0.8 * float(r.get(f'wall{number}_found') or 0) for r in rows]
        a, half = math.radians(w['heading_deg']), w['length'] / 2
        n, e = w['center']
        (x1, y1), (x2, y2) = (xy((e + s * half * math.sin(a), n + s * half * math.cos(a))) for s in (-1, 1))
        out.append(f'<path d="M{x1} {y1}L{x2} {y2}" stroke="{WALL}" stroke-width="6">{moving("opacity", found)}</path>')
        out.append(f'<text x="{(x1 + x2) / 2 + 8}" y="{(y1 + y2) / 2 - 8}" font-size="12" '
                   f'fill="{MUTED}">wall, {w["height"]:g} m high</text>')

    path = 'M' + 'L'.join(f'{x} {y}' for x, y in map(xy, box))
    out.append(f'<path d="{path}" fill="none" stroke="{INK}" stroke-width="2" stroke-dasharray="2 5"/>')
    bx, by = zip(*map(xy, box))
    for i, track in tracks.items():
        last, spots, alive = xy(next(p for p in track if p)), [], []
        for p in track:
            last = xy(p) if p else last
            spots.append(last)
            alive.append(1 if p else 0.15)
        x, y = zip(*spots)
        path = 'M' + 'L'.join(f'{a} {b}' for a, b in spots)
        out.append(f'<path d="{path}" fill="none" stroke="{COLOURS[i]}" stroke-width="2" opacity="0.3"/>')
        out.append(f'<g>{moving("opacity", alive)}'
                   f'<line x1="{x[0]}" y1="{y[0]}" x2="{bx[0]}" y2="{by[0]}" stroke="{COLOURS[i]}" '
                   f'stroke-width="1.5" stroke-dasharray="4 4">{moving("x1", x)}{moving("y1", y)}'
                   f'{moving("x2", bx)}{moving("y2", by)}</line>'
                   f'<circle cx="{x[0]}" cy="{y[0]}" r="12" fill="{COLOURS[i]}" stroke="#ffffff" '
                   f'stroke-width="2">{moving("cx", x)}{moving("cy", y)}</circle>'
                   f'<text x="{x[0]}" y="{y[0] + 5}" font-size="14" font-weight="bold" fill="{INK}" '
                   f'text-anchor="middle">{i}{moving("x", x)}{moving("y", [round(v + 5, 1) for v in y])}</text></g>')
    out.append(f'<rect x="{bx[0] - 9}" y="{by[0] - 9}" width="18" height="18" rx="3" fill="{INK}" '
               f'stroke="#ffffff" stroke-width="2">{moving("x", [round(v - 9, 1) for v in bx])}'
               f'{moving("y", [round(v - 9, 1) for v in by])}</rect>')
    y = height - 12
    out.append(f'<rect x="16" y="{y - 11}" width="12" height="12" rx="2" fill="{INK}"/>'
               f'<text x="34" y="{y}" font-size="13" fill="{INK}">vehicle</text>'
               f'<text x="100" y="{y}" font-size="13" fill="{INK}">1, 2, 3: drones, with their line of sight</text>'
               f'<path d="M{WIDTH - 16 - 10 * k:.1f} {y - 4}h{10 * k:.1f}" stroke="{INK}" stroke-width="2"/>'
               f'<text x="{WIDTH - 24 - 10 * k:.1f}" y="{y}" font-size="13" text-anchor="end" fill="{INK}">10 m</text>')
    return '\n'.join(out + ['</svg>\n'])


if __name__ == '__main__':
    source = sys.argv[1] if len(sys.argv) > 1 else 'logs/latest/swarm.csv'
    target = sys.argv[2] if len(sys.argv) > 2 else 'logs/latest/flight.svg'
    with open(target, 'w') as f:
        f.write(draw(read(source), load()))
    print(f'Saved {target}. Open it in a browser.')
