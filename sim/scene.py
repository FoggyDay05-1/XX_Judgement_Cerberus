"""The pretend world: drives the vehicle, and works out what each camera and
wall sensor picks up.

Only this file, the ground station's map and the monitor know where the vehicle really
is. The vehicle is a plain box with no physics, so it costs almost nothing.
"""
import math
import random
import time

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_pb2 import Pose
from gz.transport13 import Node as GzNode
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, UInt8

from swarm.camera import Camera
from swarm.config import load

from .walls import Wall, WallSensor, load_walls


def route(cfg, t):
    """Square path with instant 90 degree turns, a deliberately harsh test.
    Returns (north, east, speed north, speed east, heading)."""
    n, e = cfg['start']
    s = cfg['speed'] * (t - cfg['start_delay'])
    if s <= 0:
        return n, e, 0.0, 0.0, 0.0
    leg, along = divmod(s, cfg['side'])
    leg = int(leg) % 4
    for i in range(leg + 1):
        d = along if i == leg else cfg['side']
        n, e = n + d * math.cos(i * math.pi / 2), e + d * math.sin(i * math.pi / 2)
    heading = leg * math.pi / 2
    return n, e, cfg['speed'] * math.cos(heading), cfg['speed'] * math.sin(heading), heading


class Scene(Node):
    def __init__(self):
        super().__init__('scene')
        cfg = load()
        self.cfg, self.cam_cfg, self.walls = cfg['target'], cfg['camera'], load_walls()
        self.size = self.cfg['size']
        self.wall_sensor = WallSensor(cfg['wall_sensor'])
        self.gz = GzNode()
        self.states, self.covered, self.ticks = {}, 0, 0
        self.truth_pub = self.create_publisher(Float32MultiArray, '/sim/vehicle', 5)
        self.sighting_pub, self.scan_pub = {}, {}
        for i in (1, 2, 3):
            self.sighting_pub[i] = self.create_publisher(
                Float32MultiArray, f'/camera_{i}/sighting', 5)
            self.scan_pub[i] = self.create_publisher(Float32MultiArray, f'/drone_{i}/wall_scan', 1)
            self.create_subscription(
                Float32MultiArray, f'/drone_{i}/state',
                lambda m, i=i: self.states.__setitem__(i, (m.data, time.monotonic())), 5)
        # For testing: cover one drone's camera (0 = none)
        self.create_subscription(UInt8, '/sim/cover_camera', self.on_cover, 5)
        self.t0 = time.monotonic()
        self.create_timer(0.1, self.tick)

    def on_cover(self, m):
        self.covered = m.data
        self.get_logger().info(f'covered camera: {m.data or "none"}')

    def tick(self):
        now = time.monotonic()
        truth = route(self.cfg, now - self.t0)
        self.truth_pub.publish(Float32MultiArray(data=truth))
        box = (truth[0], truth[1], -self.size[2] / 2)
        for i, (state, when) in self.states.items():
            if now - when > 0.5 or i == self.covered or random.random() < self.cam_cfg['miss_rate']:
                continue
            camera = Camera(self.cam_cfg)
            camera.yaw, camera.pitch = state[1:3]
            if camera.sees(state[3:6], box, self.size, truth[4], self.walls):
                error = self.cam_cfg['position_error']
                self.sighting_pub[i].publish(Float32MultiArray(
                    data=[random.gauss(truth[0], error), random.gauss(truth[1], error)]))
        self.ticks += 1
        if self.ticks % 2 == 0:
            self.move_box(truth)
            self.scan_walls(now, truth)

    def scan_walls(self, now, truth):
        length, width, height = self.size
        box = Wall(truth[:2], length, height, math.degrees(truth[4]), width)  # it reflects too
        for i, (state, when) in self.states.items():
            if now - when < 0.5:
                pos = list(state[3:6])
                self.scan_pub[i].publish(Float32MultiArray(
                    data=pos + self.wall_sensor.scan(pos, [*self.walls, box])))

    def move_box(self, truth):
        yaw = math.pi / 2 - truth[4]
        pose = Pose(name='target')  # Gazebo is x east, y north; we use north, east
        pose.position.x, pose.position.y, pose.position.z = truth[1], truth[0], self.size[2] / 2
        pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        ok, reply = self.gz.request('/world/default/set_pose', pose, Pose, Boolean, 500)
        if not (ok and reply.data):
            self.get_logger().warn('Gazebo did not move the box', throttle_duration_sec=5)
