"""Runs the whole pretend side as one program: python3 -m sim.main SWARM_CSV_FILE

Three ROS 2 nodes share it (scene, radio_sim, monitor). The drones are not in here:
each is a separate program, just as each would have its own computer.
"""
from swarm.px4 import spin

from .monitor import Monitor
from .radio import RadioSim
from .scene import Scene

spin(Scene, RadioSim, Monitor)
