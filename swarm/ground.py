"""Ground station: point once and forget, or abort. It does nothing else.

Pointing out the vehicle is one short burst of packets. After that the ground station is
silent and the drones do all the work on board. Abort is repeated until you close it, and
the drones also pass it on to each other.
"""
import time

from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, UInt8MultiArray
from std_srvs.srv import Trigger

from . import packet as pk
from .px4 import spin


BURST = 3.0  # seconds; several packets, so one lost packet does not matter


class Ground(Node):
    def __init__(self):
        super().__init__('ground')
        self.aborted = False
        self.vehicle = None      # where the operator sees it on their map
        self.point_until = None  # set when the first pointing starts
        self.seq = pk.Sequencer()
        self.tx = self.create_publisher(UInt8MultiArray, '/radio/tx', 20)
        self.create_subscription(Float32MultiArray, '/sim/vehicle', self.on_vehicle, 5)
        self.create_service(Trigger, '/cerberus/abort', self.on_abort)
        self.create_service(Trigger, '/cerberus/point', self.on_point)
        self.create_timer(0.2, self.tick)

    def on_vehicle(self, m):
        self.vehicle = (m.data[0], m.data[1], 0.0)

    def on_abort(self, _, res):
        self.aborted = True
        self.get_logger().warn('operator abort')
        res.success, res.message = True, 'abort is being broadcast'
        return res

    def on_point(self, _, res):
        self.point()
        res.success, res.message = True, 'pointed out the vehicle'
        return res

    def point(self):
        self.point_until = time.monotonic() + BURST
        self.get_logger().info('operator points out the vehicle, then goes silent')

    def tick(self):
        if self.vehicle and self.point_until is None:
            self.point()
        if self.aborted:
            packet = pk.Packet(pk.ABORT, pk.GROUND_ID, self.seq.next(time.time()))
        elif self.vehicle and time.monotonic() < self.point_until:
            packet = pk.Packet(pk.TARGET, pk.GROUND_ID, self.seq.next(time.time()), self.vehicle)
        else:
            return
        self.tx.publish(UInt8MultiArray(data=packet.encode()))


if __name__ == '__main__':
    spin(Ground)
