"""Stand-in for the XBees: broadcasts with loss, delay and a bandwidth count.

On hardware, replace this with a node that moves the same bytes over serial.
"""
import random
import time

from rclpy.node import Node
from std_msgs.msg import UInt8MultiArray

from swarm import packet as pk
from swarm.config import load


class RadioSim(Node):
    def __init__(self):
        super().__init__('radio_sim')
        cfg = load()['radio']
        self.loss = cfg['loss']
        self.delay = cfg['delay_ms'] / 1000
        self.jitter = cfg['jitter_ms'] / 1000
        self.rx = {i: self.create_publisher(UInt8MultiArray, f'/radio/rx_{i}', 20)
                   for i in (0, 1, 2, 3)}
        self.create_subscription(UInt8MultiArray, '/radio/tx', self.on_tx, 50)
        self.queue, self.bytes = [], 0
        self.create_timer(0.01, self.deliver)
        self.create_timer(10.0, self.report)

    def on_tx(self, m):
        p = pk.decode(m.data)
        if p is None:
            return
        self.bytes += len(m.data)
        for i in self.rx:
            if i != p.sender and random.random() >= self.loss:
                due = time.monotonic() + self.delay + random.uniform(-1, 1) * self.jitter
                self.queue.append((due, i, m))

    def deliver(self):
        now = time.monotonic()
        due = [q for q in self.queue if q[0] <= now]
        self.queue = [q for q in self.queue if q[0] > now]
        for _, i, m in sorted(due, key=lambda q: q[0]):
            self.rx[i].publish(m)

    def report(self):
        self.get_logger().info(f'radio payload {self.bytes * 8 / 10 / 1000:.1f} kbit/s')
        self.bytes = 0
