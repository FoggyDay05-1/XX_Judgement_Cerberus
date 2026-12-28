"""Writes the whole Gazebo world for a run: ground, walls, the vehicle and 3 hexacopters.

Usage: python3 -m sim.build_world OUTPUT_FOLDER   (run.sh does this every run)
Everything is made of plain boxes and cylinders to keep it light. The hexacopter is
shaped by the numbers in config.yaml, and matching PX4 settings go to px4.env.
"""
import math
import sys
from pathlib import Path

from swarm.config import load
from sim.walls import load_walls

# PX4's "hexa X" motor order: (degrees clockwise from the nose, spin direction)
MOTORS = [(90, 'cw'), (-90, 'ccw'), (-30, 'cw'), (150, 'ccw'), (30, 'ccw'), (-150, 'cw')]
MAX_RAD_S, MIN_RAD_S = 1000.0, 150.0
PROP_MASS = 0.016
PAINT = {1: '0.9 0.2 0.2 1', 2: '0.1 0.6 0.3 1', 3: '0.2 0.4 0.9 1'}

# Only the Gazebo parts this project needs. Camera rendering is left out.
SYSTEMS = {'physics': 'Physics', 'user-commands': 'UserCommands',
           'scene-broadcaster': 'SceneBroadcaster', 'contact': 'Contact', 'imu': 'Imu',
           'air-pressure': 'AirPressure', 'navsat': 'NavSat', 'magnetometer': 'Magnetometer'}
SETTINGS = {'magnetometer': '<use_units_gauss>false</use_units_gauss>'
                            '<use_earth_frame_ned>false</use_earth_frame_ned>'}


def noise(tag, axes):
    return f'<{tag}>' + ''.join(
        f'<{a}><noise type="gaussian"><mean>0</mean><stddev>{s}</stddev></noise></{a}>'
        for a, s in zip('xyz', axes)) + f'</{tag}>'


# Same names, rates and noise as PX4's own models.
SENSORS = f'''
      <sensor name="air_pressure_sensor" type="air_pressure">
        <always_on>1</always_on><update_rate>50</update_rate>
        <air_pressure><pressure><noise type="gaussian"><mean>0</mean><stddev>3</stddev></noise></pressure></air_pressure>
      </sensor>
      <sensor name="magnetometer_sensor" type="magnetometer">
        <always_on>1</always_on><update_rate>100</update_rate>
        {noise('magnetometer', (3e-7, 3e-7, 3e-7))}
      </sensor>
      <sensor name="imu_sensor" type="imu">
        <always_on>1</always_on><update_rate>250</update_rate>
        <imu>{noise('angular_velocity', (0.0008726646,) * 3)}
        {noise('linear_acceleration', (0.00637, 0.00637, 0.00686))}</imu>
      </sensor>
      <sensor name="navsat_sensor" type="navsat">
        <always_on>1</always_on><update_rate>30</update_rate>
      </sensor>'''


def visual(name, pose, shape, colour):
    return f'''
      <visual name="{name}"><pose>{pose}</pose><geometry>{shape}</geometry>
        <material><ambient>{colour}</ambient><diffuse>{colour}</diffuse></material></visual>'''


def block(name, centre, size, yaw, colour, solid):
    """A plain box that physics never moves."""
    shape = f'<box><size>{size[0]} {size[1]} {size[2]}</size></box>'
    solid = f'<collision name="solid"><geometry>{shape}</geometry></collision>' if solid else ''
    x, y = centre
    return f'''
    <model name="{name}"><static>true</static><pose>{x} {y} {size[2] / 2} 0 0 {yaw}</pose>
      <link name="link">{solid}{visual('look', '0 0 0 0 0 0', shape, colour)}</link></model>'''


def hexacopter(c):
    """The drone's body as text ready to go in a <model>, and its PX4 settings."""
    mass, arm, prop = c['mass_kg'], c['arm_length'], c['propeller_radius']
    k_thrust = c['motor_max_thrust_n'] / MAX_RAD_S ** 2
    hover_rad_s = math.sqrt((mass + 6 * PROP_MASS) * 9.81 / 6 / k_thrust)
    hover = (hover_rad_s - MIN_RAD_S) / (MAX_RAD_S - MIN_RAD_S)
    if not 0.1 <= hover <= 0.8:
        sys.exit(f'hexacopter: hover throttle would be {hover:.0%}; check mass and motor thrust')
    # Rough inertia: motors at the arm tips plus a central body.
    ixx, izz = 0.17 * mass * arm ** 2, 0.30 * mass * arm ** 2

    arms = rotors = plugins = ''
    params = {'MAV_TYPE': 13, 'CA_ROTOR_COUNT': 6, 'MPC_THR_HOVER': round(hover, 2)}
    for i, (deg, spin) in enumerate(MOTORS):
        a = math.radians(deg)
        x, right = arm * math.cos(a), arm * math.sin(a)
        colour = '0.8 0.1 0.1 1' if abs(deg) == 30 else '0.15 0.15 0.15 1'  # red = front
        arms += visual(f'arm_{i}', f'{x / 2:.4f} {-right / 2:.4f} 0.02 0 0 {-a:.4f}',
                       f'<box><size>{arm} 0.03 0.02</size></box>', colour)
        disc = visual('disc', '0 0 0 0 0 0',
                      f'<cylinder><radius>{prop}</radius><length>0.005</length></cylinder>',
                      '0.5 0.5 0.5 1')
        rotors += f'''
    <link name="rotor_{i}"><pose>{x:.4f} {-right:.4f} 0.06 0 0 0</pose>
      <inertial><mass>{PROP_MASS}</mass>
        <inertia><ixx>3.8e-07</ixx><iyy>2.6e-05</iyy><izz>2.63e-05</izz></inertia></inertial>{disc}
    </link>
    <joint name="rotor_{i}_joint" type="revolute">
      <parent>base_link</parent><child>rotor_{i}</child>
      <axis><xyz>0 0 1</xyz><limit><lower>-1e+16</lower><upper>1e+16</upper></limit></axis>
    </joint>'''
        plugins += f'''
    <plugin filename="gz-sim-multicopter-motor-model-system" name="gz::sim::systems::MulticopterMotorModel">
      <jointName>rotor_{i}_joint</jointName><linkName>rotor_{i}</linkName>
      <turningDirection>{spin}</turningDirection><motorNumber>{i}</motorNumber>
      <timeConstantUp>0.0125</timeConstantUp><timeConstantDown>0.025</timeConstantDown>
      <maxRotVelocity>{MAX_RAD_S}</maxRotVelocity>
      <motorConstant>{k_thrust:.6e}</motorConstant><momentConstant>0.016</momentConstant>
      <commandSubTopic>command/motor_speed</commandSubTopic>
      <rotorDragCoefficient>8.06428e-05</rotorDragCoefficient>
      <rollingMomentCoefficient>1e-06</rollingMomentCoefficient>
      <rotorVelocitySlowdownSim>10</rotorVelocitySlowdownSim><motorType>velocity</motorType>
    </plugin>'''
        params |= {f'CA_ROTOR{i}_PX': round(x, 4), f'CA_ROTOR{i}_PY': round(right, 4),
                   f'CA_ROTOR{i}_KM': 0.05 if spin == 'ccw' else -0.05,
                   f'SIM_GZ_EC_FUNC{i + 1}': 101 + i,
                   f'SIM_GZ_EC_MIN{i + 1}': int(MIN_RAD_S), f'SIM_GZ_EC_MAX{i + 1}': int(MAX_RAD_S)}

    body = f'''
    <link name="base_link">
      <inertial><mass>{mass}</mass>
        <inertia><ixx>{ixx:.5f}</ixx><iyy>{ixx:.5f}</iyy><izz>{izz:.5f}</izz></inertia></inertial>
      <collision name="body_and_legs"><pose>0 0 -0.09 0 0 0</pose>
        <geometry><box><size>0.3 0.3 0.26</size></box></geometry></collision>{visual(
        'body', '0 0 0.02 0 0 0', '<box><size>0.18 0.18 0.07</size></box>', 'PAINT')}{visual(
        'leg_left', '0 0.13 -0.11 0 0 0', '<box><size>0.25 0.015 0.22</size></box>', '0.2 0.2 0.2 1')}{visual(
        'leg_right', '0 -0.13 -0.11 0 0 0', '<box><size>0.25 0.015 0.22</size></box>', '0.2 0.2 0.2 1')}{visual(
        'camera', '0.12 0 -0.05 0 0 0', '<sphere><radius>0.04</radius></sphere>', '0 0.4 0.9 1')}{arms}{SENSORS}
    </link>{rotors}{plugins}'''
    return body, params


def build(cfg):
    lat, lon = cfg['origin']
    systems = ''.join(
        f'\n    <plugin filename="gz-sim-{f}-system" name="gz::sim::systems::{n}">{SETTINGS.get(f, "")}</plugin>'
        for f, n in SYSTEMS.items())
    # Gazebo is x east, y north; this project uses north, east.
    things = ''
    for i, w in enumerate(cfg['walls'] or [], 1):
        yaw = math.pi / 2 - math.radians(w['heading_deg'])
        things += block(f'wall_{i}', w['center'][::-1], (w['length'], 0.5, w['height']), yaw,
                        '0.6 0.6 0.6 1', solid=True)
    v = cfg['target']
    things += block('target', v['start'][::-1], v['size'], math.pi / 2, '1 0.5 0 1', solid=False)
    body, params = hexacopter(cfg['hexacopter'])
    for i, (north, east) in enumerate(cfg['take_off'], 1):
        things += f'''
    <model name="hexacopter_{i}"><pose>{east} {north} 0.24 0 0 1.5708</pose>{body.replace('PAINT', PAINT[i])}
    </model>'''
    return f'''<?xml version="1.0"?>
<sdf version="1.9"><world name="default">
    <physics type="ode"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate></physics>{systems}
    <gravity>0 0 -9.8</gravity>
    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
    <atmosphere type="adiabatic"/>
    <spherical_coordinates><surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>{lat}</latitude_deg><longitude_deg>{lon}</longitude_deg>
      <elevation>488</elevation></spherical_coordinates>
    <scene><grid>false</grid><shadows>false</shadows><ambient>0.6 0.6 0.6 1</ambient>
      <background>0.7 0.8 0.9 1</background></scene>
    <light name="sun" type="directional"><pose>0 0 100 0 0 0</pose><cast_shadows>false</cast_shadows>
      <direction>0.2 0.5 -0.8</direction><diffuse>0.9 0.9 0.9 1</diffuse></light>
    <model name="ground"><static>true</static><link name="link">
      <collision name="solid"><geometry><plane><normal>0 0 1</normal><size>1 1</size></plane></geometry></collision>{visual(
          'look', '0 0 0 0 0 0', '<plane><normal>0 0 1</normal><size>500 500</size></plane>', '0.55 0.6 0.5 1')}
    </link></model>{things}
</world></sdf>
''', params


if __name__ == '__main__':
    load_walls()  # stops here with a message if a wall is badly placed
    out = Path(sys.argv[1])
    sdf, params = build(load())
    (out / 'world.sdf').write_text(sdf)
    (out / 'px4.env').write_text(''.join(f'export PX4_PARAM_{k}={v}\n' for k, v in params.items()))
