# Indoor room-to-room robot

A two-wheel robot that maps a home with a 2D lidar and then drives to a named room.
A camera watches for low objects the lidar cannot see.

It has **no wheel encoders and no IMU**. Position comes from the lidar (`rf2o`).

## Hardware

| Part | Details |
|---|---|
| Computer | Linux PC with ROS 2 Humble and an NVIDIA GPU (RTX 4060) |
| Lidar | SLLIDAR C1, USB. Mounted backwards (handled in software) |
| Motor controller | ESP32, USB serial, 115200 baud |
| Motors | Two, of different strengths |
| Camera | Lenovo FHD Webcam, 0.64 m high |
| Size | 38 cm long, 65 cm wide, 31 cm between wheels |

ESP32 pins: left `ENA=5, IN1=18, IN2=19`; right `ENB=21, IN3=22, IN4=23`; LED `2`.

## How it works

```
Mapping:     lidar -> rf2o + slam_toolbox -> map
             keyboard -> teleop -> serial_bridge -> ESP32 -> motors

Navigation:  room name -> Nav2 -> serial_bridge -> ESP32 -> motors
             lidar -> AMCL (position) and Nav2 (obstacles)
             camera -> camera_safety -> Nav2 (low obstacles)
```

Position chain: `map -> odom -> base_link -> laser`

Full charts with every function: [docs/dataflow/DATAFLOW.md](docs/dataflow/DATAFLOW.md)

## Folders

| Folder | Contents |
|---|---|
| `src/robot_nav/` | The ROS 2 package: nodes, launch files, settings |
| `laptop/` | Camera AI (`perception.py`, `config.py`) and the older camera-only robot |
| `esp32/robot_controller/` | Motor firmware |
| `esp32/wifi_tuner/` | Separate firmware to tune motor power from a phone |
| `calibration/` | Measured camera tilt and focal length |
| `maps/` | Saved map and rooms (created when you save the first map) |

---

# Setup (only once)

### 1. ROS packages

```zsh
sudo apt install ros-humble-desktop ros-humble-slam-toolbox \
  ros-humble-navigation2 ros-humble-nav2-bringup python3-colcon-common-extensions wmctrl
```

### 2. Lidar and odometry drivers

They live in a separate workspace, `~/ros2_ws`:

```zsh
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/Slamtec/sllidar_ros2.git
git clone -b ros2 https://github.com/MAPIRlab/rf2o_laser_odometry.git
cd ~/ros2_ws && source /opt/ros/humble/setup.zsh && colcon build
```

In `rf2o_laser_odometry/launch/rf2o_laser_odometry.launch.py`, `init_pose_from_topic` must be `''`.
Otherwise rf2o waits forever and publishes nothing.

### 3. Python environment

The conda env is named `robot` and must use the same Python version as ROS Humble (3.10):

```zsh
conda create -n robot python=3.10     # skip if it already exists
conda activate robot
pip install torch transformers opencv-python numpy pyserial pygame pyyaml
```

### 4. USB permission

```zsh
sudo usermod -aG dialout $USER        # then log out and log in
ls -l /dev/serial/by-id/              # you should see the lidar and the ESP32
```

The launch files already use these fixed `by-id` names. If yours differ, add
`lidar_port:=...` and `esp32_port:=...` to the launch command.

### 5. Flash the ESP32

Open `esp32/robot_controller/robot_controller.ino` in the Arduino IDE
(ESP32 board package **3.x**) and upload it.

### 6. Build this project

```zsh
conda activate robot
cd ~/indoor_ai_robot
source ~/ros2_ws/install/setup.zsh
colcon build
```

Do **not** use `--symlink-install`: the nodes would run with the wrong Python.
**Build again after every change** to code or to the YAML files.

---

# Running

## In every new terminal

```zsh
conda activate robot
source ~/ros2_ws/install/setup.zsh
source ~/indoor_ai_robot/install/setup.zsh
```

## Step 1: Test the motors (wheels off the ground)

Terminal 1:
```zsh
ros2 run robot_nav serial_bridge --ros-args \
  --params-file ~/indoor_ai_robot/src/robot_nav/config/robot.yaml \
  -p port:=/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0
```

Terminal 2:
```zsh
ros2 run robot_nav teleop --ros-args \
  --params-file ~/indoor_ai_robot/src/robot_nav/config/robot.yaml
```

Click the small window, then drive:

| Key | Action |
|---|---|
| `W` / `S` | forward / back |
| `A` / `D` | spin left / right |
| `W`+`A`, `W`+`D` | curve |
| `Shift` | tighter curve |
| `Up` / `Down` | faster / slower |
| `Space` | stop |

Check that both wheels turn the right way. Stop both programs with `Ctrl+C`.

## Step 2: Make a map

```zsh
ros2 launch robot_nav mapping.launch.py
```

This starts the lidar, odometry, mapping, motor bridge, keyboard window and RViz.
Drive slowly through every room and return to where you started.

Check from another terminal:
```zsh
ros2 topic hz /scan
ros2 topic hz /odom_rf2o
ros2 run tf2_tools view_frames
```

## Step 3: Measure the robot speed (once)

Keep mapping running, leave 1.5 m of free space in front, then:

```zsh
ros2 run robot_nav calibrate
```

Put the printed values in `config/robot.yaml` (`max_wheel_speed`) and
`config/nav2_params.yaml` (speed limits), then build again.

## Step 4: Save the map and name the rooms

With mapping still running:

```zsh
ros2 run robot_nav save_map              # writes maps/home.yaml
```

Drive into a room and save it. Repeat for each room:

```zsh
ros2 run robot_nav rooms add kitchen
ros2 run robot_nav rooms list
```

Then stop mapping with `Ctrl+C`.

## Step 5: Calibrate the camera

Needed again only if the camera moves. Put at least 3 marks on the floor straight ahead,
measure their distance from the point under the lens, then:

```zsh
ros2 run robot_nav camera_calibrate 0.8 1.2 2.0
```

Click the marks, nearest first. Press `s` to save, `r` to redo, `q` to quit.

Or let the lidar do it (no marks needed): with navigation running with the camera on and
the robot standing still facing walls or furniture 0.5-2.5 m away:
```zsh
python3 tools/camera_fit.py          # shows how far camera obstacles are from the lidar walls
python3 tools/camera_fit.py --save   # writes the best tilt (old file kept as .bak-HHMMSS)
```
Restart navigation afterwards. Run it again whenever the camera is bumped.

## Step 6: Drive to a room

Place the robot where you started the map, then:

```zsh
ros2 launch robot_nav navigation.launch.py
```

In another terminal:

```zsh
ros2 run robot_nav rooms go kitchen
```

`Ctrl+C` cancels the trip. If the robot is somewhere else, first tell it where it is:

```zsh
ros2 run robot_nav rooms start bedroom   # or "2D Pose Estimate" in RViz
```

### Launch options

| Option | Default | Meaning |
|---|---|---|
| `camera:=false` | on for navigation | Drive without the camera |
| `teleop:=true` | off for navigation | Add the keyboard window |
| `rviz:=false` | on | Do not open RViz |
| `rear_filter:=true` | off | Ignore the area behind the robot |
| `map:=/path/map.yaml` | `maps/home.yaml` | Use another map |
| `lidar_x:=` `lidar_y:=` `lidar_yaw:=` | `0`, `0`, `3.14159` | Lidar position on the robot |

---

## Go anywhere (recommended)

With navigation running, from wherever the robot is:
```zsh
cd ~/indoor_ai_robot
python3 tools/go.py hall              # one room
python3 tools/go.py hall start        # hall, then back to the start
python3 tools/go.py room_1 room_2 start
python3 tools/go.py --plan room_3     # show the plan and doors only, no driving
python3 tools/go.py --list            # rooms
python3 tools/go.py --exact room_2    # stop exactly on the label instead of inside the room
```
It checks the position (re-finds the robot from the lidar if needed), asks Nav2 for a
path, and finds narrow doors along it on the map by itself. The robot is 65 cm wide and
the doors ~75-80 cm, too tight for Nav2: for each door it lines up in front with Nav2,
then `pass_door.py` drives through the middle using the live lidar (stops if anything is
within 1 cm of the body). Then it plans again until the room is reached.
If something goes wrong it decides by itself and carries on; one failed move is never the
end. No path -> clear old obstacle marks and re-plan (then try the room label itself).
Nav2 stuck -> clear marks, re-find the position, re-plan. Already within 0.5 m of a door's
line-up spot -> no Nav2, the lidar turns the robot and drives through. Door stopped -> back
out and re-plan. Going round in circles -> `unstick.py` moves 0.3 m towards open space.
It only gives up when the way left has not got shorter in 6 plans in a row, or after
10 minutes. Every (re-)plan is printed: route length, each door, where it
lines up and which way it faces. At a door, `pass_door.py`
drives along ONE straight line through the doorway. The map gives the line roughly and the
live lidar corrects it on every scan. If the robot is not lined up well enough for that
door, it backs up along the line and comes again (5 tries at most). Where there is no room
to turn (room_1), `tight.py` plans a few short moves with the real 38 x 65 cm body.
Every step is in `log/pass_door.txt`. If Nav2 does not arrive, the robot re-finds its position and plans again.

It stops **inside** the room, not at the door: from the label it finds the most open
floor of that room (within 2.5 m) on the map. `start` is always exact.
With the camera on (default), the camera's floor points go into Nav2's costmaps, and
`pass_door.py` also stops if the camera sees something low in the doorway that the lidar
can't see (run `tools/camera_fit.py` first so the camera distances are right).

**A new house:** nothing above is stored per room or per door. Make a map (Step 2), add
rooms with `rooms add` (one label anywhere in each room is enough), save, then use `go.py`.

| Tool | What it does |
|---|---|
| `tools/set_pose.py` | Finds the robot on the map from the lidar and tells AMCL |
| `tools/go.py <rooms...>` | Goes to rooms, handles narrow doors by itself |
| `tools/go_safe.py <stops...>` | Nav2 only, in order; cancels if the robot gets lost |
| `tools/pass_door.py --line X,Y,DEG --end D` | Drives through one door along its line (`go.py` calls it) |
| `tools/pass_door.py --free` | Gets the robot out of a tight corner |
| `tools/sim/run.sh room_3 start` | Tests `go.py` in a simulated house; the real robot does not move |
| `tools/unstick.py [m]` | Moves the robot out of a tight spot towards the most open side (lidar only) |
| `tools/pass_door.py --line X,Y,DEG --look` | Only measures the door; no driving |
| `tools/nav_watch.py` | Prints position, map fit and speed commands while driving |
| `tools/odom_check.py` | Tests whether lidar odometry measures moves and turns correctly |
| `tools/fix_map_area.py` | Corrects part of the map from the live lidar (backs up the old map) |
| `tools/map_view.py` | Makes `maps/map.html`, the map with room labels |
| `tools/camera_fit.py [--save]` | Fixes the camera tilt by matching camera obstacles to the lidar |

# Problems

| Problem | What to do |
|---|---|
| `Package 'robot_nav' not found` | Run the three `source` / `activate` lines |
| `No module named serial` / `pygame` / `torch` | `conda activate robot`, then build again |
| `ImportError` from `transformers` or wrong Python | `which python3` must show `envs/robot`. If not, run `conda deactivate` until no env is active, then `conda activate robot` |
| Cannot open the serial port | Check `ls /dev/serial/by-id/` and the `dialout` group |
| `/odom_rf2o` is silent | Check `init_pose_from_topic` is `''` |
| Keys do nothing | Click the teleop window |
| Robot does not move in navigation | Camera feed lost stops the motors. Check the camera or use `camera:=false` |
| Changes have no effect | Run `colcon build` again |

# Safety

- Test motors with the wheels off the ground first.
- Stay near the robot while it drives, ready to press `Ctrl+C` or cut the power.
- Motors stop if commands stop (0.3 s in the bridge, 0.5 s in the ESP32).
- The camera treats a person like any other obstacle. It does not wait for them.

# Not measured yet

- `max_wheel_speed` (0.30 m/s is a guess until Step 3).
- Lidar x/y position.
- Camera distance in front of the wheel axle (0.19 m is assumed).
