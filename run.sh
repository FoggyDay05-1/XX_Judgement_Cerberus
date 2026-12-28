#!/bin/bash
# Cerberus Mk2: 3 equal hexacopters keep a moving vehicle in view, in simulation.
#   ./run.sh         no window, runs until Ctrl-C
#   ./run.sh gui     same, with the 3D Gazebo window
#   ./run.sh demo    timed tour of everything, then a score (add "gui" to watch,
#                    and 1, 2 or 3 to choose which drone is lost; 3 if not given)
#   ./run.sh abort   from another terminal: send every drone home
#   ./run.sh point   from another terminal: point out the vehicle again if it was lost
cd "$(dirname "$0")" || exit 1
PX4=${PX4_DIR:-$HOME/PX4-Autopilot}; BUILD=$PX4/build/px4_sitl_default
source /opt/ros/jazzy/setup.bash
source "${PX4_WS:-$HOME/ros2_px4_ws}/install/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42} PYTHONUNBUFFERED=1
operator() { timeout 10 ros2 service call "/cerberus/$1" std_srvs/srv/Trigger; }
cover_camera() { timeout 10 ros2 topic pub --once -w 1 /sim/cover_camera std_msgs/msg/UInt8 "data: $1" > /dev/null; }

GUI=; DEMO=; LOSE=3
for arg in "$@"; do case $arg in
  gui) GUI=1;; demo) DEMO=1;; [123]) LOSE=$arg;; abort|point) operator "$arg"; exit;;
  *) sed -n '2,8s/^# *//p' run.sh; exit 1;;
esac; done
if pgrep -x 'px4|MicroXRCEAgent' >/dev/null || pgrep -f 'gz sim' >/dev/null; then
  echo "PX4, Gazebo or the DDS agent is already running. Close it first."; exit 1; fi
[ -x "$BUILD/bin/px4" ] || { echo "PX4 is not built: run 'make px4_sitl' in $PX4"; exit 1; }

# --- Build this run's world, with the walls, vehicle and drones already in it
RUN=$PWD/logs/$(date +%Y%m%d_%H%M%S); mkdir -p "$RUN"; ln -sfn "$RUN" logs/latest
python3 -m sim.build_world "$RUN" || exit 1
source "$RUN/px4.env"
export GZ_PARTITION=cerberus_$$

# --- Clean stop: only ever touches programs this script started
pids=()
start() { local log=$1; shift; "$@" > "$RUN/$log.log" 2>&1 & pids+=($!); }
cleanup() {
  trap - EXIT INT TERM
  kill -INT "${pids[@]}" 2>/dev/null; sleep 1; kill -TERM "${pids[@]}" 2>/dev/null
  for sig in TERM KILL; do  # Gazebo can ignore TERM
    for p in $(pgrep -f 'gz sim'); do
      tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx "GZ_PARTITION=$GZ_PARTITION" && kill -$sig $p
    done; sleep 0.5
  done
  kill -KILL "${pids[@]}" 2>/dev/null
}
trap cleanup EXIT; trap 'exit 130' INT TERM

# --- Gazebo, then one PX4 autopilot per drone, all at once
echo "Starting (about 15 seconds)..."
start gazebo gz sim -r -s --verbose=1 "$RUN/world.sdf"
[ -n "$GUI" ] && start gazebo_window gz sim -g
start dds MicroXRCEAgent udp4 -p 8888
# Airframe 4001 is PX4's generic Gazebo multicopter; px4.env reshapes it into our hexacopter.
export PX4_SYS_AUTOSTART=4001 PX4_GZ_STANDALONE=1 PX4_GZ_WORLD=default
# They fly home at 30, 35 and 40 m, above anything the formation climbs to over a wall.
# No ground app or RC in simulation. If a drone's own program stops: fly home.
export PX4_PARAM_NAV_DLL_ACT=0 PX4_PARAM_COM_RC_IN_MODE=4 PX4_PARAM_COM_OBL_RC_ACT=3
export PX4_PARAM_UXRCE_DDS_SYNCT=0  # drone.py uses PX4's own clock
[ -z "$PX4_LOGS" ] && export PX4_PARAM_SDLOG_BACKEND=0  # PX4_LOGS=1 ./run.sh keeps flight logs (big)
for i in 1 2 3; do
  mkdir -p "$RUN/px4_$i"
  start "px4_$i" env -C "$RUN/px4_$i" PX4_GZ_MODEL_NAME=hexacopter_$i \
    PX4_PARAM_RTL_RETURN_ALT=$((25 + i * 5)) PX4_PARAM_RTL_DESCEND_ALT=10 \
    "$BUILD/bin/px4" -d -i $i "$BUILD/etc"
done
for i in 1 2 3; do
  for _ in $(seq 200); do grep -q 'Startup script returned' "$RUN/px4_$i.log" && break; sleep 0.2; done
  grep -q 'Startup script returned successfully' "$RUN/px4_$i.log" && continue
  echo "PX4 $i failed to start. See $RUN/px4_$i.log"; exit 1
done

# --- Cerberus: one program per drone, one for the ground station, one for the pretend world
for i in 1 2 3; do start "drone_$i" python3 -m swarm.drone $i; drone_pid[i]=$!; done
start sim python3 -m sim.main "$RUN/swarm.csv"
start ground python3 -m swarm.ground
echo "Running after $SECONDS s. Logs: logs/latest"

if [ -n "$DEMO" ]; then
  sleep 24; echo "Covering drone 1's camera for about 8 seconds"; cover_camera 1
  sleep 7; cover_camera 0
  sleep 4; echo "Stopping drone $LOSE's program"; kill -TERM ${drone_pid[LOSE]}
  sleep 13; echo "Operator abort"; operator abort > "$RUN/abort.log" 2>&1
  for _ in $(seq 90); do
    landed=$(grep -il 'disarmed by landing' "$RUN"/px4_?.log | wc -l)
    [ "$landed" = 3 ] && break; sleep 1; done
  echo "$landed of 3 drones landed"; echo
  python3 -m sim.report "$RUN/swarm.csv"
else
  wait
fi
