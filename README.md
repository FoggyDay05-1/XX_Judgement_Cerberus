<h1 align="center">Cerberus</h1>
<p align="center"><b>Three drones, no leader: a swarm that keeps a moving vehicle in view and finds the walls in its way</b></p>
<p align="center">
  <img src="https://img.shields.io/badge/ROS%202-Jazzy-blue" alt="ROS 2 Jazzy">
  <img src="https://img.shields.io/badge/Gazebo-Harmonic-orange" alt="Gazebo Harmonic">
  <img src="https://img.shields.io/badge/PX4-SITL-green" alt="PX4 SITL">
  <img src="https://img.shields.io/badge/Python-NumPy-lightgrey" alt="Python, NumPy">
</p>

![Three drones surround a vehicle, find walls, and carry on after one is lost](charts/demo.gif)

<p align="center"><em>Replay of a simulated flight, drones drawn four times larger. Drone 1 is stopped partway through and the other two close the gap. <a href="charts/flight.svg">Flight map</a></em></p>

## The idea

One drone loses sight of a vehicle as soon as a wall gets in the way. Cerberus uses three hexacopters, spread evenly around it. All three run the same program on board and agree by radio on who watches from where, so a blocked camera or a lost drone doesn't lose the vehicle. They start with no map, and share each wall they find.

The operator points out the vehicle once, and can abort at any time. The drones only watch and report: no payload and no use of force.

## Key results

Every full demo flight in Gazebo, with 10 % of radio packets lost, one camera covered and one drone stopped on purpose:

| | Current version, 3 flights | Before the last fixes, 5 flights |
|---|:---:|:---:|
| Vehicle fully in at least one camera | **100 %** | **100 %** |
| Vehicle fully in all three cameras | **100 %** | 86 to 100 % |
| Walls found | **all, no false ones** | all, no false ones |
| Closest two drones came | 4.5 m | 4.1 m |
| Closest a drone came to a wall | 4.3 m | 3.5 m |

*Percentages are shares of recorded samples, from 6 seconds after all three have joined up. The three-camera row covers the time before a drone is stopped. The last fixes keep drones clear of one flying home; they don't change how the vehicle is kept in view.*

## The drones

![Three hexacopters with red motors on a workshop table, with their radio controllers](charts/drones.jpg)

<p align="center"><em>The three hexacopters. Cerberus itself has only flown in simulation so far.</em></p>

## How it works

| Step | What it does | File |
|---|---|---|
| 1. Point | The ground station radios the vehicle's position once, then goes silent | [`ground.py`](swarm/ground.py) |
| 2. Track | Each drone combines its own sightings with those the others radio in | [`tracker.py`](swarm/tracker.py) |
| 3. Agree | Any drone can propose a plan. All follow the newest, and fixed rules settle ties | [`formation.py`](swarm/formation.py) |
| 4. Find walls | Laser scanner hits become a shared map of 1 m squares with heights | [`wall_map.py`](swarm/wall_map.py) |
| 5. Move | The formation follows, turns to see past walls, and climbs over them | [`agent.py`](swarm/agent.py) |
| 6. Stay safe | Drones keep their distance, hold if the vehicle is lost, and go home after 10 s | [`agent.py`](swarm/agent.py) |

Each radio message is 57 bytes. If a drone's program stops, PX4 flies it home above the others.

<details>
<summary><b>See who decides what</b></summary>

![Operator, ground station, drones and PX4, and what each one decides](charts/command.svg)

There is also a diagram of the [ROS 2 nodes and topics](charts/ros2_graph.svg).

</details>

## Run it

```bash
./run.sh demo gui            # 2-minute tour in the 3D window, then a score
./run.sh demo 1              # same tour without the window, losing drone 1 (or 2, or 3)
./run.sh gui                 # fly until Ctrl-C
./run.sh point               # from a second terminal: point out the vehicle again if it was lost
./run.sh abort               # from a second terminal: send every drone home
python3 -m pytest tests      # 44 checks of the logic, no simulator needed
```

Every setting, including the walls, is in [`config.yaml`](config.yaml). The drones' code is in [`swarm/`](swarm), the simulated world and scoring in [`sim/`](sim). Each run saves its logs in `logs/`.

<details>
<summary><b>Set up a new computer (Ubuntu 24.04)</b></summary>

1. Install [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html), then:

   ```bash
   sudo apt install ros-jazzy-ros-gz python3-numpy python3-yaml python3-pil python3-pytest
   ```

2. Build PX4, newer than 1.17. Its setup script also installs Gazebo Harmonic:

   ```bash
   git clone https://github.com/PX4/PX4-Autopilot.git --recursive ~/PX4-Autopilot
   bash ~/PX4-Autopilot/Tools/setup/ubuntu.sh
   cd ~/PX4-Autopilot && make px4_sitl
   ```

3. Build `px4_msgs`, matching your PX4 version, and the Micro XRCE-DDS Agent in `~/ros2_px4_ws`, following the [PX4 ROS 2 guide](https://docs.px4.io/main/en/ros2/user_guide).

If yours are in other folders, set `PX4_DIR` and `PX4_WS`. These steps haven't been tried on a clean machine.

</details>

## Limits

- Everything is simulated, and nothing here has flown on real hardware. Wind, GPS error and battery life are left out.
- Cameras and wall sensors work by geometry, with added errors and misses. There is no image recognition, and the vehicle is a plain box.
- In one earlier flight a wall hid the vehicle from one drone for about 5 seconds, which is the 86 % above. The planning hasn't changed since, so it can happen again.
- Walls must be under 15 m, and stay on the map for the whole flight.
- On a patched PX4 1.17, drones tipped over in some longer flights. The cause isn't known. It hasn't been seen on newer versions.

## Credits

Designed and written by Shivam Mukherjee. Claude had a minimal part: optimisation, file structure and a few late fixes.
