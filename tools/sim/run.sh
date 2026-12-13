#!/bin/zsh
# Test go.py in a simulated copy of the house. The real robot is never touched:
# own ROS domain (77; DOMAIN=70..79 to run several at once), this computer only.
#   tools/sim/run.sh room_3 start            SIM_SEED=2 tools/sim/run.sh hall
#   TOOLS=/other/tools tools/sim/run.sh ...  test another copy of the tools
HERE=${0:A:h}; ROOT=${HERE:h:h}; TOOLS=${TOOLS:-$ROOT/tools}; OUT=${OUT:-/tmp/robot_sim}; mkdir -p $OUT
export SIM_OUT=$OUT/truth.json SIM_SEED=${SIM_SEED:-1} SIM_START=${SIM_START:-0.068,0.058,0.057}
E=(env -i HOME=$HOME PATH=/usr/bin:/bin ROS_DOMAIN_ID=${DOMAIN:-77} ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR=$OUT/ros SIM_OUT=$SIM_OUT SIM_SEED=$SIM_SEED SIM_START=$SIM_START)
setopt no_monitor
$E zsh -c "source /opt/ros/humble/setup.zsh; exec /usr/bin/python3 $HERE/sim_robot.py" > $OUT/sim.log 2>&1 &
SIM=$!
sleep 2
$E setsid zsh -c "source /opt/ros/humble/setup.zsh; exec ros2 launch nav2_bringup bringup_launch.py map:=$ROOT/maps/home.yaml params_file:=${PARAMS:-$ROOT/src/robot_nav/config/nav2_params.yaml} use_sim_time:=false autostart:=true" > $OUT/nav2.log 2>&1 &
NAV=$!
trap 'kill -INT -- -$NAV 2>/dev/null; kill $SIM 2>/dev/null; sleep 4; kill -KILL -- -$NAV 2>/dev/null' EXIT
for i in {1..60}; do [[ $(grep -c "Managed nodes are active" $OUT/nav2.log) -ge 2 ]] && break; sleep 1; done
sleep 3
$E zsh -c "source /opt/ros/humble/setup.zsh; timeout ${LIMIT:-400} /usr/bin/python3 $TOOLS/go.py $*" 2>&1 | tee $OUT/go.log | grep -v "^t=" | tr '\r' '\n' | grep -v "APPROACH \|THROUGH .*way\|INSIDE .*way\|^ *[0-9.]*/[0-9.]* m\|^$"
sleep 1; python3 -c "
import json; d=json.load(open('$SIM_OUT')); d.pop('trail'); print('REALLY HAPPENED:', d)"
