"""Makes the README's animated GIF: python3 -m sim.video [swarm.csv] [out.gif]

Replays a recorded flight in Gazebo with a camera following the vehicle, and draws the map
beside it. No window opens and nothing is flown: every position comes from swarm.csv. The
drones are drawn larger than life, or they would be specks.
"""
import csv
import math
import os
import subprocess
import sys
import tempfile
import threading
from pathlib import Path

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.image_pb2 import Image as GzImage
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.world_control_pb2 import WorldControl
from gz.transport13 import Node
from PIL import Image, ImageDraw, ImageFont

from swarm.config import load
from .build_world import MOTORS, block, visual

SPEED_UP, FRAME = 4, 0.1          # times faster than life; seconds each picture shows for
READ = 1.3                        # pause this long on each new caption
BIGGER = 4                        # drones are drawn this many times their real size
SIZE, TOP, BOTTOM = 470, 50, 46   # each panel is a square of SIZE pixels, between two bands
SHARP = 2                         # draw at this many times the size, then shrink
VIEW = math.radians(68)           # width of the following camera's view
BEHIND, ABOVE = 30.0, 38.0        # where that camera sits: metres south of the vehicle, and up
AIM_NORTH, AIM_UP = 0.0, 3.0      # the spot it looks at, measured from the vehicle
COLOURS = {1: (37, 125, 224), 2: (244, 114, 48), 3: (0, 184, 148)}
INK, MUTED, GRID, PAPER = (25, 25, 25), (102, 102, 102), (232, 232, 232), (255, 255, 255)
FONTS = '/usr/share/fonts/truetype/liberation/LiberationSans-'


def font(size, bold=False):
    return ImageFont.truetype(f"{FONTS}{'Bold' if bold else 'Regular'}.ttf", size * SHARP)


# ---------- the recorded flight

def read(path):
    """One entry per picture: vehicle, drones, walls found, and a caption."""
    with open(path) as f:
        rows = list(csv.DictReader(f))
    t = [float(r['t']) for r in rows]
    first = next(k for k, r in enumerate(rows) if r['mode1'] == 'TAKEOFF')
    home = [k for k, r in enumerate(rows) if 'RETURN' in (r[f'mode{i}'] for i in COLOURS)]
    end = t[home[0]] + 6 if home else t[-1]
    walls = [c for c in rows[0] if c.endswith('_found')]

    def number(r, name):
        return float(r[name]) if r[name] else None

    frames, now, k, blind, wall_news = [], t[first], first, 0, None
    heading, last_box = 0.0, None
    while now < min(end, t[-1]):
        while t[k + 1] <= now:
            k += 1
        a, b, part = rows[k], rows[k + 1], (now - t[k]) / (t[k + 1] - t[k])

        def between(name):
            x, y = number(a, name), number(b, name)
            return None if x is None else x if y is None else x + (y - x) * part
        box = between('box_n'), between('box_e')
        if last_box and math.dist(box, last_box) > 0.2:
            heading = math.atan2(box[1] - last_box[1], box[0] - last_box[0])
        last_box = box
        drones = {i: tuple(between(c + str(i)) for c in 'ned') for i in COLOURS if a[f'n{i}']}
        found = [number(a, c) or 0.0 for c in walls]
        blind = blind + 1 if a['mode1'] == 'TRACK' and a['own1'] == '0' else 0
        if any(found) and wall_news is None:
            wall_news = now
        modes = [a[f'mode{i}'] for i in COLOURS]
        if 'RETURN' in modes:
            text = 'Operator aborts: the drones fly home'
        elif 'LOST' in modes and modes.count('TRACK') == 2:
            text = f"Drone {modes.index('LOST') + 1}'s program is stopped: the other two close the gap"
        elif blind >= 3:
            text = "Drone 1's camera is covered: it follows using the others' sightings"
        elif wall_news and now - wall_news < 8:
            text = 'Nobody told them about walls: they find them and share them by radio'
        elif modes.count('TRACK') == 3:
            text = 'Three equal drones agree who watches from where. There is no leader'
        else:
            text = 'The operator points out the vehicle once. The drones do the rest'
        frames.append(dict(box=box, heading=heading, drones=drones, found=found, text=text))
        now += SPEED_UP * FRAME
    # A covered camera is only certain after a few pictures: carry the caption back.
    for k in range(len(frames) - 2):
        if frames[k + 2]['text'].startswith('Drone 1') and not frames[k]['text'].startswith('Drone 1'):
            frames[k]['text'] = frames[k + 2]['text']
    return frames


# ---------- the 3D view

def rgba(colour):
    return ' '.join(f'{c / 255 * 0.7:.3f}' for c in colour) + ' 1'  # sunlight brightens it


def big_drone(i, cfg):
    arm, prop = cfg['arm_length'] * BIGGER, cfg['propeller_radius'] * BIGGER
    look = visual('body', '0 0 0 0 0 0', f'<cylinder><radius>{arm * 0.45}</radius>'
                  f'<length>{0.09 * BIGGER}</length></cylinder>', rgba(COLOURS[i]))
    for k, (deg, _) in enumerate(MOTORS):
        a = math.radians(-deg)
        x, y = arm * math.cos(a), arm * math.sin(a)
        look += visual(f'arm{k}', f'{x / 2} {y / 2} 0 0 0 {a}',
                       f'<box><size>{arm} {0.04 * BIGGER} {0.03 * BIGGER}</size></box>', '0.2 0.2 0.2 1')
        look += visual(f'prop{k}', f'{x} {y} {0.05 * BIGGER} 0 0 0', f'<cylinder><radius>{prop}</radius>'
                       f'<length>0.03</length></cylinder>', rgba(COLOURS[i]))
    return f'<model name="drone_{i}"><static>true</static><pose>0 0 -50 0 0 0</pose>' \
           f'<link name="link">{look}</link></model>'


def world(cfg):
    things = ''
    for g in range(-100, 161, 10):  # the same 10 m grid as the map
        things += block(f'grid_n{g}', (g, 30), (0.12, 260, 0.02), 0, '0.47 0.52 0.43 1', False)
        things += block(f'grid_e{g}', (30, g), (260, 0.12, 0.02), 0, '0.47 0.52 0.43 1', False)
    for k, w in enumerate(cfg['walls'] or []):
        things += block(f'wall_{k}', w['center'][::-1], (w['length'], 0.5, w['height']),
                        math.pi / 2 - math.radians(w['heading_deg']), '0.62 0.6 0.58 1', False)
    things += block('target', (0, 0), cfg['target']['size'], 0, '0.1 0.1 0.1 1', False)
    things += ''.join(big_drone(i, cfg['hexacopter']) for i in COLOURS)
    pixels = SIZE * SHARP
    return f'''<?xml version="1.0"?><sdf version="1.9"><world name="default">
    <physics type="ode"><max_step_size>0.1</max_step_size><real_time_factor>0</real_time_factor></physics>
    <gravity>0 0 0</gravity>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <scene><grid>false</grid><shadows>true</shadows><ambient>0.65 0.65 0.65 1</ambient>
      <background>0.75 0.84 0.93 1</background></scene>
    <light name="sun" type="directional"><pose>0 0 100 0 0 0</pose><cast_shadows>true</cast_shadows>
      <direction>0.3 0.4 -0.85</direction><diffuse>0.8 0.8 0.8 1</diffuse></light>
    <model name="ground"><static>true</static><link name="link">{visual('look', '0 0 -0.02 0 0 0',
        '<plane><normal>0 0 1</normal><size>600 600</size></plane>', '0.56 0.62 0.51 1')}</link></model>
    <model name="eye"><static>true</static><link name="link"><sensor name="eye" type="camera">
      <always_on>1</always_on><update_rate>10</update_rate><topic>eye</topic><camera>
      <horizontal_fov>{VIEW}</horizontal_fov><image><width>{pixels}</width><height>{pixels}</height></image>
      <clip><near>0.5</near><far>500</far></clip></camera></sensor></link></model>{things}</world></sdf>'''


class Eye:
    """The following camera: x east, y north, z up, looking north and down."""

    def __init__(self, x, y):
        self.x, self.y = x, y - BEHIND
        self.pitch = math.atan2(ABOVE - AIM_UP, BEHIND + AIM_NORTH)

    def pixel(self, x, y, z):
        forward = (y - self.y) * math.cos(self.pitch) + (ABOVE - z) * math.sin(self.pitch)
        up = (y - self.y) * math.sin(self.pitch) - (ABOVE - z) * math.cos(self.pitch)
        k = SIZE * SHARP / 2 / math.tan(VIEW / 2) / forward
        return SIZE * SHARP / 2 + (x - self.x) * k, SIZE * SHARP / 2 - up * k


def add_pose(message, name, x, y, z, yaw=0.0, pitch=0.0):
    p = message.pose.add(name=name)
    p.position.x, p.position.y, p.position.z = x, y, z
    cy, sy, cp, sp = (f(a / 2) for a in (yaw, pitch) for f in (math.cos, math.sin))
    p.orientation.w, p.orientation.x = cy * cp, -sy * sp
    p.orientation.y, p.orientation.z = cy * sp, sy * cp


def film(frames, cfg):
    """Pose everything, take one picture, repeat."""
    arrived, picture = threading.Event(), []
    os.environ['GZ_PARTITION'] = f'cerberus_video_{os.getpid()}'
    node = Node()

    def on_image(m):
        picture[:] = [Image.frombytes('RGB', (m.width, m.height), m.data)]
        arrived.set()
    node.subscribe(GzImage, 'eye', on_image)
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder) / 'world.sdf'
        path.write_text(world(cfg))
        gazebo = subprocess.Popen(['gz', 'sim', '-s', '--headless-rendering', '-v', '1', str(path)],
                                  start_new_session=True)
        try:
            smooth = None
            for number, f in enumerate(frames):
                n, e = f['box']
                smooth = (n, e) if smooth is None else tuple(
                    s + 0.15 * (x - s) for s, x in zip(smooth, (n, e)))
                eye = f['eye'] = Eye(smooth[1], smooth[0])
                poses = Pose_V()
                add_pose(poses, 'eye', eye.x, eye.y, ABOVE, math.pi / 2, eye.pitch)
                add_pose(poses, 'target', e, n, cfg['target']['size'][2] / 2, math.pi / 2 - f['heading'])
                for i in COLOURS:
                    if i in f['drones']:
                        dn, de, dd = f['drones'][i]
                        add_pose(poses, f'drone_{i}', de, dn, max(-dd, 0.3), math.atan2(n - dn, e - de))
                    else:
                        add_pose(poses, f'drone_{i}', 0, 0, -50)
                for attempt in range(60):  # the first picture waits for Gazebo to load
                    ok, _ = node.request('/world/default/set_pose_vector', poses, Pose_V, Boolean, 1000)
                    # The picture taken in a step may still show the step before: use the second.
                    for _ in range(2):
                        arrived.clear()
                        node.request('/world/default/control', WorldControl(pause=True, multi_step=1),
                                     WorldControl, Boolean, 1000)
                        ok = arrived.wait(2.0) and ok
                    if ok:
                        break
                else:
                    sys.exit('Gazebo gave no picture')
                yield picture[0].copy()
        finally:
            os.killpg(gazebo.pid, 15)
            try:
                gazebo.wait(5)
            except subprocess.TimeoutExpired:
                os.killpg(gazebo.pid, 9)


# ---------- drawing

def badge(draw, x, y, i, r=11):
    r *= SHARP
    draw.ellipse((x - r, y - r, x + r, y + r), fill=COLOURS[i], outline=PAPER, width=2 * SHARP)
    draw.text((x, y), str(i), font=font(13, True), fill=INK, anchor='mm')


def dashed(draw, a, b, colour, width):
    n = max(1, int(math.dist(a, b) / (7 * SHARP)))
    for k in range(0, n, 2):
        p, q = ([u + (v - u) * s / n for u, v in zip(a, b)] for s in (k, min(k + 1, n)))
        draw.line((*p, *q), fill=colour, width=width)


def draw_3d(picture, f, cfg):
    draw, eye = ImageDraw.Draw(picture), f['eye']
    n, e = f['box']
    centre = eye.pixel(e, n, 1)
    for i, (dn, de, dd) in f['drones'].items():
        dashed(draw, eye.pixel(de, dn, -dd), centre, COLOURS[i], 2 * SHARP)
    for i, (dn, de, dd) in f['drones'].items():
        x, y = eye.pixel(de, dn, -dd)
        badge(draw, x, y - 27 * SHARP, i, 10)
    draw.text((10 * SHARP, (SIZE - 22) * SHARP), f'3D replay, drones drawn {BIGGER}x larger', font=font(12), fill=INK)
    return picture


def draw_map(frames, k, cfg):
    side = SIZE * SHARP
    picture = Image.new('RGB', (side, side), PAPER)
    draw = ImageDraw.Draw(picture)
    points = [p[:2] for f in frames for p in (*f['drones'].values(), f['box'])]
    (low_n, low_e), (high_n, high_e) = ([g(p[a] for p in points) for a in (0, 1)] for g in (min, max))
    scale = (side - 100 * SHARP) / max(high_n - low_n, high_e - low_e)
    mid_n, mid_e = (low_n + high_n) / 2, (low_e + high_e) / 2

    def xy(n, e):
        return side / 2 + (e - mid_e) * scale, side / 2 - (n - mid_n) * scale
    for g in range(-200, 201, 10):
        x, y = xy(g, g)
        draw.line((x, 0, x, side), fill=GRID, width=SHARP)
        draw.line((0, y, side, y), fill=GRID, width=SHARP)
    f = frames[k]
    for w, found in zip(cfg['walls'] or [], f['found']):
        a, half = math.radians(w['heading_deg']), w['length'] / 2
        n, e = w['center']
        ends = [xy(n + s * half * math.cos(a), e + s * half * math.sin(a)) for s in (-1, 1)]
        shade = tuple(round(215 + (c - 215) * found) for c in INK)
        draw.line((*ends[0], *ends[1]), fill=shade, width=6 * SHARP)
    trail = [xy(*g['box']) for g in frames[:k + 1]]
    for p, q in list(zip(trail, trail[1:]))[::2]:
        draw.line((*p, *q), fill=MUTED, width=2 * SHARP)
    for i in COLOURS:
        path = [xy(*g['drones'][i][:2]) for g in frames[:k + 1] if i in g['drones']]
        if len(path) > 1:
            draw.line(path, fill=tuple((c + 2 * 255) // 3 for c in COLOURS[i]), width=2 * SHARP)
    x, y = trail[-1]
    for i, (dn, de, _) in f['drones'].items():
        dashed(draw, xy(dn, de), (x, y), COLOURS[i], 2 * SHARP)
    for i, (dn, de, _) in f['drones'].items():
        badge(draw, *xy(dn, de), i)
    r = 7 * SHARP
    draw.rounded_rectangle((x - r, y - r, x + r, y + r), 2 * SHARP, fill=INK, outline=PAPER, width=SHARP)
    draw.text((10 * SHARP, (SIZE - 22) * SHARP), 'Map: walls darken as they are found', font=font(12), fill=INK)
    return picture


def main(source, target):
    cfg, frames = load(), read(source)
    pictures = []
    for k, view in enumerate(film(frames, cfg)):
        page = Image.new('RGB', (2 * SIZE * SHARP, (TOP + SIZE + BOTTOM) * SHARP), PAPER)
        page.paste(draw_3d(view, frames[k], cfg), (0, TOP * SHARP))
        page.paste(draw_map(frames, k, cfg), (SIZE * SHARP, TOP * SHARP))
        draw = ImageDraw.Draw(page)
        draw.text((12 * SHARP, TOP * SHARP / 2), 'Cerberus Mk2: three drones keep a moving vehicle in view',
                  font=font(18, True), fill=INK, anchor='lm')
        draw.text(((2 * SIZE - 12) * SHARP, TOP * SHARP / 2), f'Simulation, {SPEED_UP}x speed',
                  font=font(13), fill=MUTED, anchor='rm')
        draw.text((SIZE * SHARP, (TOP + SIZE + BOTTOM / 2) * SHARP), frames[k]['text'],
                  font=font(17, True), fill=INK, anchor='mm')
        pictures.append(page.resize((2 * SIZE, TOP + SIZE + BOTTOM), Image.LANCZOS))
    # One set of colours for the whole film, taken from a few pictures of it, plus swatches
    # of the drones' colours so that they stay true.
    sample = Image.new('RGB', (pictures[0].width, pictures[0].height * 4 + 300))
    for j in range(4):
        sample.paste(pictures[j * (len(pictures) - 1) // 3], (0, j * pictures[0].height))
    swatches = [*COLOURS.values(), *(tuple((c + 2 * 255) // 3 for c in x) for x in COLOURS.values())]
    for j, colour in enumerate(swatches):
        sample.paste(colour, (0, sample.height - 50 * (j + 1), sample.width, sample.height - 50 * j))
    colours = sample.quantize(128, method=Image.Quantize.MEDIANCUT)
    pictures = [p.quantize(palette=colours, dither=Image.Dither.NONE) for p in pictures]
    show = [FRAME + (READ if k == 0 or f['text'] != frames[k - 1]['text'] else 0)
            for k, f in enumerate(frames)]
    show = [round(1000 * s) for s in show[:-1]] + [2000]
    pictures[0].save(target, save_all=True, append_images=pictures[1:], duration=show, loop=0, optimize=False)
    print(f'Saved {target}: {len(pictures)} pictures, {sum(show) / 1000:.0f} s, '
          f'{os.path.getsize(target) / 1e6:.1f} MB')


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else 'logs/latest/swarm.csv',
         sys.argv[2] if len(sys.argv) > 2 else 'logs/latest/flight.gif')
