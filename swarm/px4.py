"""Shared PX4 topic naming, QoS and coordinate helpers."""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.experimental.events_executor import EventsExecutor
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

PX4_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE,
                     history=HistoryPolicy.KEEP_LAST, depth=1)


def topic(drone_id, direction, name, msg_type):
    """PX4 appends _vN to topics whose message version is above zero."""
    v = getattr(msg_type, 'MESSAGE_VERSION', 0)
    return f'/uav_{drone_id}/fmu/{direction}/{name}' + (f'_v{v}' if v else '')


def to_shared(msg, origin):
    """PX4 local NED (origin where that drone started) -> shared NED.

    Height stays relative to each drone's own start, so this assumes level ground.
    """
    north = math.radians(msg.ref_lat - origin[0]) * 6371000.0
    east = math.radians(msg.ref_lon - origin[1]) * 6371000.0 * math.cos(math.radians(origin[0]))
    return (msg.x + north, msg.y + east, msg.z)


def spin(*node_types):
    """Run one or more nodes until stopped. The events executor sleeps until something
    happens, which uses far less processor time than the usual one."""
    rclpy.init()
    executor = EventsExecutor()
    nodes = [n() for n in node_types]
    for node in nodes:
        executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():  # otherwise it was only stopped halfway through sending
            raise
    finally:
        rclpy.try_shutdown()
