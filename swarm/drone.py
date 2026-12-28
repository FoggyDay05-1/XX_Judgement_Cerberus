"""The program on each drone's own computer: joins its brain (agent.py) to PX4 and the radio."""
import sys
import time

from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleLocalPosition, VehicleStatus)
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, UInt8MultiArray

from . import packet as pk
from .agent import Agent, Config
from .camera import Camera
from .config import load
from .px4 import PX4_QOS, spin, to_shared, topic

NAN = float('nan')


class DroneNode(Node):
    def __init__(self):
        self.id = int(sys.argv[1])  # python3 -m swarm.drone 1
        super().__init__(f'drone_{self.id}')
        settings = load()
        self.origin = settings['origin']
        self.agent = Agent(self.id, Config(**settings['swarm']))
        self.seq = pk.Sequencer()
        self.camera = Camera(settings['camera'])
        self.state_pub = self.create_publisher(Float32MultiArray, f'/drone_{self.id}/state', 5)
        self.pos = self.status = None
        self.pos_time = 0.0
        self.px4_time = 0
        self.engaged = False
        self.ticks = 0
        self.last_mode, self.last_plan = pk.IDLE, None

        def pub(name, t):
            return self.create_publisher(t, topic(self.id, 'in', name, t), PX4_QOS)
        self.offboard_pub = pub('offboard_control_mode', OffboardControlMode)
        self.setpoint_pub = pub('trajectory_setpoint', TrajectorySetpoint)
        self.command_pub = pub('vehicle_command', VehicleCommand)
        self.create_subscription(
            VehicleLocalPosition, topic(self.id, 'out', 'vehicle_local_position', VehicleLocalPosition),
            self.on_position, PX4_QOS)
        self.create_subscription(
            VehicleStatus, topic(self.id, 'out', 'vehicle_status', VehicleStatus),
            self.on_status, PX4_QOS)
        self.radio_tx = self.create_publisher(UInt8MultiArray, '/radio/tx', 20)
        self.create_subscription(
            UInt8MultiArray, f'/radio/rx_{self.id}',
            lambda m: self.agent.on_packet(m.data, time.monotonic()), 20)
        self.create_subscription(
            Float32MultiArray, f'/camera_{self.id}/sighting',
            lambda m: self.agent.on_sighting(m.data[0], m.data[1], time.monotonic()), 5)
        self.create_subscription(  # where the drone was, then every hit seen from there
            Float32MultiArray, f'/drone_{self.id}/wall_scan',
            lambda m: self.agent.on_wall_scan(m.data[:3], m.data[3:]), 1)
        self.map_pub = self.create_publisher(Float32MultiArray, f'/drone_{self.id}/wall_map', 1)
        self.create_timer(1.0, lambda: self.map_pub.publish(  # only for the record
            Float32MultiArray(data=self.agent.walls.squares.ravel().tolist())))
        self.create_timer(0.05, self.tick)

    def on_position(self, m):
        if m.xy_valid and m.z_valid and m.v_xy_valid and m.xy_global:
            self.pos = to_shared(m, self.origin)
            self.pos_time = time.monotonic()
            # Stamp commands with PX4's own clock. The computer's clock drifts from
            # simulated time, which makes PX4 think commands are old and fly home.
            self.px4_time = m.timestamp

    def on_status(self, m):
        self.status = m
        armed = m.arming_state == VehicleStatus.ARMING_STATE_ARMED
        if m.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD and armed:
            if not self.engaged:
                self.get_logger().info(f'armed, OFFBOARD')
            self.engaged = True
        elif self.engaged and pk.RETURN not in (self.agent.mode, self.last_mode):
            # A pilot or a PX4 failsafe took over. Never fight that.
            self.get_logger().warn(f'PX4 left OFFBOARD, leaving the swarm')
            self.agent.mode = pk.RETURN
        elif armed and self.agent.mode != pk.IDLE and (
                m.failsafe or m.nav_state != VehicleStatus.NAVIGATION_STATE_AUTO_RTL):
            # Same while flying home: pointing out the vehicle must not undo it.
            self.agent.mode, self.agent.recallable = pk.RETURN, False

    def tick(self):
        now = time.monotonic()
        if self.pos is None or self.status is None:
            return
        if now - self.pos_time > 0.5:
            return  # no valid position: stop streaming so PX4's own failsafe acts
        self.ticks += 1
        vel, yaw = self.agent.tick(now, self.pos)
        mode = self.agent.mode
        if self.last_mode == pk.RETURN != mode:
            self.engaged = False  # called back: ask PX4 for control again
        self.log_changes()
        believed = self.agent.tracker.estimate(now)
        if believed:
            self.camera.aim(self.pos, (*believed, 0.0), 0.05)
            self.state_pub.publish(Float32MultiArray(
                data=[float(mode), self.camera.yaw, self.camera.pitch, *self.pos, *believed,
                      float(self.agent.plan.number)]))
        if self.ticks % 2 == 0:
            raw = self.agent.state_packet(self.seq.next(time.time()), now, self.pos)
            self.radio_tx.publish(UInt8MultiArray(data=raw))
        offboard = self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        if mode == pk.IDLE or (mode == pk.RETURN and not offboard):
            return
        if mode == pk.RETURN and self.engaged and self.ticks % 20 == 0:
            self.command(VehicleCommand.VEHICLE_CMD_NAV_RETURN_TO_LAUNCH)
        self.stream(vel, yaw)
        if not self.engaged and mode != pk.RETURN and self.ticks % 20 == 0:
            if not offboard:
                self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
            elif self.status.pre_flight_checks_pass:
                self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)

    def stream(self, vel, yaw):
        self.offboard_pub.publish(OffboardControlMode(timestamp=self.px4_time, velocity=True))
        self.setpoint_pub.publish(TrajectorySetpoint(
            timestamp=self.px4_time, position=[NAN] * 3, velocity=[float(v) for v in vel],
            acceleration=[NAN] * 3, jerk=[NAN] * 3,
            yaw=NAN if yaw is None else yaw, yawspeed=NAN))

    def command(self, command, p1=0.0, p2=0.0):
        self.command_pub.publish(VehicleCommand(
            timestamp=self.px4_time, command=command,
            param1=p1, param2=p2, target_system=self.status.system_id, target_component=1,
            source_system=self.status.system_id, source_component=1, from_external=True))

    def log_changes(self):
        a = self.agent
        if a.mode != self.last_mode:
            self.get_logger().info(
                f'{pk.MODE_NAMES[self.last_mode]} -> {pk.MODE_NAMES[a.mode]}')
            self.last_mode = a.mode
        if a.plan != self.last_plan and a.plan.number:
            self.get_logger().info(f'plan {a.plan.number}: slots {a.plan.slots}, turn {a.plan.turn}')
        self.last_plan = a.plan


if __name__ == '__main__':
    spin(DroneNode)
