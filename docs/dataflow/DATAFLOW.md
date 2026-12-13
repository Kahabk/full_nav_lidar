# Robot data flow

Solid arrow = function call or start. Dotted arrow = data.

Blue = robot code, grey = old or separate code, pink = ESP32, yellow = ROS topic, orange = hardware or person, purple = other program, green = file.

## 01. Startup: what the launch files start

```mermaid
flowchart TB
  subgraph G_sb["src/robot_nav/robot_nav/serial_bridge.py"]
    sb_main["<b>main()</b><br/>start node"]
  end
  subgraph G_tp["src/robot_nav/robot_nav/teleop.py"]
    tp_main["<b>main()</b><br/>start node"]
  end
  subgraph G_sf["src/robot_nav/robot_nav/scan_filter.py"]
    sf_main["<b>main()</b><br/>start node"]
  end
  subgraph G_cs["src/robot_nav/robot_nav/camera_safety.py"]
    cs_main["<b>main()</b><br/>start node and loop"]
  end
  subgraph G_lc["src/robot_nav/robot_nav/launch_common.py"]
    lc_robot_base["<b>robot_base()</b><br/>start shared nodes"]
  end
  subgraph G_mp["src/robot_nav/launch/mapping.launch.py"]
    mp_generate_launch_description["<b>generate_launch_description()</b><br/>start mapping mode"]
  end
  subgraph G_nv["src/robot_nav/launch/navigation.launch.py"]
    nv_generate_launch_description["<b>generate_launch_description()</b><br/>start navigation mode"]
  end
  x_user{{"You: keyboard and mouse"}}:::hw
  x_lidar{{"Lidar SLLIDAR C1"}}:::hw
  x_lasertf[["laser_tf: static transform"]]:::ext
  x_rf2o[["rf2o: lidar odometry"]]:::ext
  f_robot[("config/robot.yaml")]:::file
  x_slam[["slam_toolbox: makes map"]]:::ext
  x_rviz[["RViz"]]:::ext
  x_nav2[["Nav2: planner and controller"]]:::ext
  x_amcl[["AMCL: where am I on the map"]]:::ext
  x_mapsrv[["map_server"]]:::ext
  f_map[("maps/home.yaml + .pgm")]:::file
  x_user -->|"ros2 launch mapping"| mp_generate_launch_description
  x_user -->|"ros2 launch navigation"| nv_generate_launch_description
  mp_generate_launch_description --> lc_robot_base
  nv_generate_launch_description -->|"camera=true"| lc_robot_base
  lc_robot_base -->|"lidar driver"| x_lidar
  lc_robot_base --> sf_main
  lc_robot_base --> x_lasertf
  lc_robot_base --> x_rf2o
  lc_robot_base --> sb_main
  lc_robot_base -->|"only if camera=true"| cs_main
  f_robot -.->|"settings"| lc_robot_base
  mp_generate_launch_description --> x_slam
  mp_generate_launch_description --> tp_main
  mp_generate_launch_description --> x_rviz
  nv_generate_launch_description --> x_nav2
  nv_generate_launch_description --> x_amcl
  nv_generate_launch_description --> x_mapsrv
  nv_generate_launch_description --> x_rviz
  nv_generate_launch_description -->|"only if teleop=true"| tp_main
  f_map -.-> x_mapsrv
  class sb_main func
  class tp_main func
  class sf_main func
  class cs_main func
  class lc_robot_base func
  class mp_generate_launch_description func
  class nv_generate_launch_description func
  classDef func fill:#e3f2fd,stroke:#1565c0,color:#000
  classDef old fill:#eeeeee,stroke:#757575,color:#000
  classDef ino fill:#fce4ec,stroke:#ad1457,color:#000
  classDef topic fill:#fff9c4,stroke:#f9a825,color:#000
  classDef hw fill:#ffccbc,stroke:#d84315,color:#000
  classDef ext fill:#e1bee7,stroke:#6a1b9a,color:#000
  classDef file fill:#c8e6c9,stroke:#2e7d32,color:#000
```

## 02. Lidar, position, map and calibrate

```mermaid
flowchart LR
  subgraph G_sf["src/robot_nav/robot_nav/scan_filter.py"]
    sf_ScanFilter_init["<b>ScanFilter.__init__()</b><br/>set up topics and TF"]
    sf_ScanFilter_rear_in_laser["<b>ScanFilter.rear_in_laser()</b><br/>find the rear angle"]
    sf_ScanFilter_on_scan["<b>ScanFilter.on_scan()</b><br/>filter or pass each scan"]
    sf_main["<b>main()</b><br/>start node"]
  end
  subgraph G_cal["src/robot_nav/robot_nav/calibrate.py"]
    cal_yaw_of["<b>yaw_of()</b><br/>quaternion to angle"]
    cal_Calibrate_init["<b>Calibrate.__init__()</b><br/>read robot.yaml, set up topics"]
    cal_Calibrate_on_odom["<b>Calibrate.on_odom()</b><br/>save x, y, angle"]
    cal_Calibrate_wait["<b>Calibrate.wait()</b><br/>send one speed for some time"]
    cal_Calibrate_run_test["<b>Calibrate.run_test()</b><br/>drive and measure"]
    cal_main["<b>main()</b><br/>run both tests, print results"]
  end
  subgraph G_sm["src/robot_nav/robot_nav/save_map.py"]
    sm_main["<b>main()</b><br/>save map files"]
  end
  x_lidar{{"Lidar SLLIDAR C1"}}:::hw
  t_scanraw(["/scan_raw"]):::topic
  x_lasertf[["laser_tf: static transform"]]:::ext
  t_tf(["TF: map, odom, base_link, laser"]):::topic
  t_scan(["/scan"]):::topic
  x_rf2o[["rf2o: lidar odometry"]]:::ext
  x_slam[["slam_toolbox: makes map"]]:::ext
  x_amcl[["AMCL: where am I on the map"]]:::ext
  x_nav2[["Nav2: planner and controller"]]:::ext
  t_odom(["/odom_rf2o"]):::topic
  t_map(["/map"]):::topic
  x_mapsrv[["map_server"]]:::ext
  f_map[("maps/home.yaml + .pgm")]:::file
  f_pg[("maps/home.posegraph")]:::file
  f_robot[("config/robot.yaml")]:::file
  t_cmd(["/cmd_vel"]):::topic
  x_lidar -.-> t_scanraw
  sf_main --> sf_ScanFilter_init
  sf_ScanFilter_init -->|"subscribes"| sf_ScanFilter_on_scan
  t_scanraw -.-> sf_ScanFilter_on_scan
  sf_ScanFilter_on_scan -->|"if filter ON"| sf_ScanFilter_rear_in_laser
  x_lasertf -.->|"base_link to laser"| t_tf
  t_tf -.-> sf_ScanFilter_rear_in_laser
  sf_ScanFilter_on_scan -.-> t_scan
  t_scan -.-> x_rf2o
  t_scan -.-> x_slam
  t_scan -.-> x_amcl
  t_scan -.-> x_nav2
  x_rf2o -.-> t_odom
  x_rf2o -.->|"odom to base_link"| t_tf
  x_slam -.-> t_map
  x_slam -.->|"map to odom when mapping"| t_tf
  x_amcl -.->|"map to odom when navigating"| t_tf
  x_mapsrv -.-> t_map
  t_map -.-> x_amcl
  t_map -.-> x_nav2
  t_map -.-> sm_main
  sm_main -.-> f_map
  sm_main -.-> f_pg
  f_map -.-> x_mapsrv
  t_odom -.-> cal_Calibrate_on_odom
  t_odom -.-> x_nav2
  cal_main --> cal_Calibrate_init
  cal_main --> cal_Calibrate_run_test
  cal_main -->|"final stop"| cal_Calibrate_wait
  f_robot -.-> cal_Calibrate_init
  cal_Calibrate_init -->|"subscribes"| cal_Calibrate_on_odom
  cal_Calibrate_on_odom --> cal_yaw_of
  cal_Calibrate_on_odom -.->|"x, y, angle"| cal_Calibrate_run_test
  cal_Calibrate_run_test --> cal_Calibrate_wait
  cal_Calibrate_wait -.-> t_cmd
  class sf_ScanFilter_init,sf_ScanFilter_rear_in_laser,sf_ScanFilter_on_scan,sf_main func
  class cal_yaw_of,cal_Calibrate_init,cal_Calibrate_on_odom,cal_Calibrate_wait,cal_Calibrate_run_test,cal_main func
  class sm_main func
  classDef func fill:#e3f2fd,stroke:#1565c0,color:#000
  classDef old fill:#eeeeee,stroke:#757575,color:#000
  classDef ino fill:#fce4ec,stroke:#ad1457,color:#000
  classDef topic fill:#fff9c4,stroke:#f9a825,color:#000
  classDef hw fill:#ffccbc,stroke:#d84315,color:#000
  classDef ext fill:#e1bee7,stroke:#6a1b9a,color:#000
  classDef file fill:#c8e6c9,stroke:#2e7d32,color:#000
```

## 03. Driving: keyboard or Nav2 to motors

```mermaid
flowchart LR
  subgraph G_sb["src/robot_nav/robot_nav/serial_bridge.py"]
    sb_twist_to_wheels["<b>twist_to_wheels()</b><br/>speed to wheel values"]
    sb_lift["<b>lift()</b><br/>add power so motors do not stall"]
    sb_ramp["<b>ramp()</b><br/>smooth speed change"]
    sb_SerialBridge_init["<b>SerialBridge.__init__()</b><br/>read settings, start 50 Hz timer"]
    sb_SerialBridge_open["<b>SerialBridge.open()</b><br/>open USB port"]
    sb_SerialBridge_write["<b>SerialBridge.write()</b><br/>send text to ESP32"]
    sb_SerialBridge_close["<b>SerialBridge.close()</b><br/>close USB, retry in 1 s"]
    sb_SerialBridge_hard_stop["<b>SerialBridge.hard_stop()</b><br/>speed 0, send S"]
    sb_SerialBridge_on_cmd["<b>SerialBridge.on_cmd()</b><br/>receive speed command"]
    sb_SerialBridge_on_cam["<b>SerialBridge.on_cam()</b><br/>receive camera alive signal"]
    sb_SerialBridge_tick["<b>SerialBridge.tick()</b><br/>main loop 50 Hz"]
    sb_SerialBridge_shutdown["<b>SerialBridge.shutdown()</b><br/>stop motors at exit"]
    sb_main["<b>main()</b><br/>start node"]
  end
  subgraph G_tp["src/robot_nav/robot_nav/teleop.py"]
    tp_wheels_for["<b>wheels_for()</b><br/>keys to wheel speeds"]
    tp_Teleop_init["<b>Teleop.__init__()</b><br/>open window, start 20 Hz timer"]
    tp_Teleop_publish["<b>Teleop.publish()</b><br/>wheel speeds to /cmd_vel"]
    tp_Teleop_tick["<b>Teleop.tick()</b><br/>read keyboard"]
    tp_Teleop_draw["<b>Teleop.draw()</b><br/>draw window"]
    tp_main["<b>main()</b><br/>start node"]
  end
  subgraph G_rc["esp32/robot_controller/robot_controller.ino"]
    rc_stopMotors["<b>stopMotors()</b><br/>all power off"]
    rc_toPwm["<b>toPwm()</b><br/>value to PWM power"]
    rc_drive["<b>drive()</b><br/>set direction and power"]
    rc_handleLine["<b>handleLine()</b><br/>read M or S command"]
    rc_setup["<b>setup()</b><br/>runs once at start"]
    rc_loop["<b>loop()</b><br/>read USB, 0.5 s watchdog"]
  end
  x_user{{"You: keyboard and mouse"}}:::hw
  x_window[["Screen window"]]:::ext
  t_cmd(["/cmd_vel"]):::topic
  x_nav2[["Nav2: planner and controller"]]:::ext
  t_alive(["/camera_safety/alive"]):::topic
  f_robot[("config/robot.yaml")]:::file
  x_motors{{"Left and right motors"}}:::hw
  x_user -.->|"WASD keys"| tp_Teleop_tick
  tp_main --> tp_Teleop_init
  tp_main -->|"final stop"| tp_Teleop_publish
  tp_Teleop_init -->|"timer 20 Hz"| tp_Teleop_tick
  tp_Teleop_tick --> tp_wheels_for
  tp_Teleop_tick --> tp_Teleop_publish
  tp_Teleop_tick --> tp_Teleop_draw
  tp_Teleop_draw -.-> x_window
  tp_Teleop_publish -.-> t_cmd
  x_nav2 -.-> t_cmd
  t_cmd -.-> sb_SerialBridge_on_cmd
  t_alive -.-> sb_SerialBridge_on_cam
  f_robot -.-> sb_SerialBridge_init
  f_robot -.-> tp_Teleop_init
  sb_main --> sb_SerialBridge_init
  sb_main --> sb_SerialBridge_shutdown
  sb_SerialBridge_init -->|"timer 50 Hz"| sb_SerialBridge_tick
  sb_SerialBridge_on_cmd --> sb_twist_to_wheels
  sb_SerialBridge_on_cmd -.->|"target speeds"| sb_SerialBridge_tick
  sb_SerialBridge_on_cam -.->|"camera ok?"| sb_SerialBridge_tick
  sb_SerialBridge_tick -->|"if USB closed"| sb_SerialBridge_open
  sb_SerialBridge_tick -->|"no command or no camera"| sb_SerialBridge_hard_stop
  sb_SerialBridge_tick --> sb_ramp
  sb_SerialBridge_tick --> sb_lift
  sb_SerialBridge_tick --> sb_SerialBridge_write
  sb_SerialBridge_open --> sb_SerialBridge_hard_stop
  sb_SerialBridge_hard_stop --> sb_SerialBridge_write
  sb_SerialBridge_write -->|"USB error"| sb_SerialBridge_close
  sb_SerialBridge_shutdown --> sb_SerialBridge_hard_stop
  sb_SerialBridge_shutdown --> sb_SerialBridge_close
  sb_SerialBridge_write -.->|"USB: M left right, or S"| rc_loop
  rc_setup --> rc_stopMotors
  rc_loop --> rc_handleLine
  rc_loop -->|"0.5 s no command"| rc_stopMotors
  rc_handleLine -->|"M"| rc_drive
  rc_handleLine -->|"S"| rc_stopMotors
  rc_drive --> rc_toPwm
  rc_drive -.->|"PWM"| x_motors
  rc_stopMotors -.->|"off"| x_motors
  class sb_twist_to_wheels,sb_lift,sb_ramp,sb_SerialBridge_init,sb_SerialBridge_open,sb_SerialBridge_write,sb_SerialBridge_close,sb_SerialBridge_hard_stop,sb_SerialBridge_on_cmd,sb_SerialBridge_on_cam,sb_SerialBridge_tick,sb_SerialBridge_shutdown,sb_main func
  class tp_wheels_for,tp_Teleop_init,tp_Teleop_publish,tp_Teleop_tick,tp_Teleop_draw,tp_main func
  class rc_stopMotors,rc_toPwm,rc_drive,rc_handleLine,rc_setup,rc_loop ino
  classDef func fill:#e3f2fd,stroke:#1565c0,color:#000
  classDef old fill:#eeeeee,stroke:#757575,color:#000
  classDef ino fill:#fce4ec,stroke:#ad1457,color:#000
  classDef topic fill:#fff9c4,stroke:#f9a825,color:#000
  classDef hw fill:#ffccbc,stroke:#d84315,color:#000
  classDef ext fill:#e1bee7,stroke:#6a1b9a,color:#000
  classDef file fill:#c8e6c9,stroke:#2e7d32,color:#000
```

## 04. Camera safety and camera calibration

```mermaid
flowchart LR
  subgraph G_sb["src/robot_nav/robot_nav/serial_bridge.py"]
    sb_SerialBridge_on_cam["<b>SerialBridge.on_cam()</b><br/>receive camera alive signal"]
  end
  subgraph G_cm["src/robot_nav/robot_nav/camera.py"]
    cm_open_camera["<b>open_camera()</b><br/>open camera device"]
    cm_CameraThread_init["<b>CameraThread.__init__()</b><br/>start camera thread"]
    cm_CameraThread_run["<b>CameraThread.run()</b><br/>read frames nonstop"]
    cm_CameraThread_latest["<b>CameraThread.latest()</b><br/>give newest frame and age"]
    cm_CameraThread_stop["<b>CameraThread.stop()</b><br/>stop thread"]
    cm_GroundProjector_init["<b>GroundProjector.__init__()</b><br/>save camera geometry"]
    cm_GroundProjector_to_ground["<b>GroundProjector.to_ground()</b><br/>pixel to metres"]
    cm_GroundProjector_to_pixel["<b>GroundProjector.to_pixel()</b><br/>metres to pixel"]
    cm_GroundProjector_row_at_distance["<b>GroundProjector.row_at_distance()</b><br/>distance to image row"]
    cm_draw_grid["<b>draw_grid()</b><br/>draw yellow distance lines"]
    cm_load_calibration["<b>load_calibration()</b><br/>read calibration file"]
    cm_solve_tilt_focal["<b>solve_tilt_focal()</b><br/>find tilt and focal length"]
  end
  subgraph G_cc["src/robot_nav/robot_nav/camera_calibrate.py"]
    cc_main["<b>main()</b><br/>click marks, solve, save"]
  end
  subgraph G_cs["src/robot_nav/robot_nav/camera_safety.py"]
    cs_CameraSafety_init["<b>CameraSafety.__init__()</b><br/>load calibration, AI, camera"]
    cs_CameraSafety_publish_camera_tf["<b>CameraSafety.publish_camera_tf()</b><br/>publish camera position"]
    cs_CameraSafety_floor_contacts["<b>CameraSafety.floor_contacts()</b><br/>find where floor ends"]
    cs_CameraSafety_cloud["<b>CameraSafety.cloud()</b><br/>points to PointCloud2"]
    cs_CameraSafety_image_msg["<b>CameraSafety.image_msg()</b><br/>picture to ROS Image"]
    cs_CameraSafety_step_once["<b>CameraSafety.step_once()</b><br/>process one frame"]
    cs_CameraSafety_lost_view["<b>CameraSafety.lost_view()</b><br/>camera lost picture"]
    cs_CameraSafety_show_view["<b>CameraSafety.show_view()</b><br/>publish and show picture"]
    cs_main["<b>main()</b><br/>start node and loop"]
  end
  subgraph G_pc["laptop/perception.py"]
    pc_FloorSegmenter_init["<b>FloorSegmenter.__init__()</b><br/>load SegFormer AI"]
    pc_FloorSegmenter_segment["<b>FloorSegmenter.segment()</b><br/>MAIN: picture to floor mask"]
    pc_FloorSegmenter_labeled_view["<b>FloorSegmenter.labeled_view()</b><br/>coloured view with labels"]
  end
  x_cam{{"USB camera"}}:::hw
  x_user{{"You: keyboard and mouse"}}:::hw
  f_camcfg[("config/camera.yaml")]:::file
  f_cal[("calibration/camera.yaml")]:::file
  t_tf(["TF: map, odom, base_link, laser"]):::topic
  t_img(["/camera_safety/image"]):::topic
  x_window[["Screen window"]]:::ext
  t_obs(["/camera_safety/obstacles"]):::topic
  t_free(["/camera_safety/free"]):::topic
  t_alive(["/camera_safety/alive"]):::topic
  x_nav2[["Nav2: planner and controller"]]:::ext
  x_cam -.->|"frames"| cm_CameraThread_run
  cm_CameraThread_init -->|"thread"| cm_CameraThread_run
  cm_CameraThread_run --> cm_open_camera
  cm_CameraThread_run -.->|"newest frame"| cm_CameraThread_latest
  x_user -.->|"clicks on floor marks"| cc_main
  f_camcfg -.-> cc_main
  f_camcfg -.-> cs_CameraSafety_init
  cc_main --> cm_CameraThread_init
  cc_main --> cm_CameraThread_latest
  cc_main --> cm_CameraThread_stop
  cc_main --> cm_solve_tilt_focal
  cc_main --> cm_GroundProjector_init
  cc_main --> cm_draw_grid
  cc_main -.->|"saves"| f_cal
  f_cal -.-> cm_load_calibration
  cs_main --> cs_CameraSafety_init
  cs_main --> cs_CameraSafety_step_once
  cs_main -->|"at exit"| cm_CameraThread_stop
  cs_CameraSafety_init --> cm_load_calibration
  cs_CameraSafety_init --> cm_GroundProjector_init
  cs_CameraSafety_init --> cm_GroundProjector_row_at_distance
  cs_CameraSafety_init --> cs_CameraSafety_publish_camera_tf
  cs_CameraSafety_init --> pc_FloorSegmenter_init
  cs_CameraSafety_init --> cm_CameraThread_init
  cs_CameraSafety_publish_camera_tf -.->|"base_link to camera"| t_tf
  cs_CameraSafety_step_once --> cm_CameraThread_latest
  cs_CameraSafety_step_once --> pc_FloorSegmenter_segment
  cs_CameraSafety_step_once --> cs_CameraSafety_floor_contacts
  cs_CameraSafety_step_once --> cm_GroundProjector_to_ground
  cs_CameraSafety_step_once --> cs_CameraSafety_cloud
  cs_CameraSafety_step_once --> pc_FloorSegmenter_labeled_view
  cs_CameraSafety_step_once --> cm_draw_grid
  cs_CameraSafety_step_once --> cs_CameraSafety_show_view
  cs_CameraSafety_step_once -->|"camera lost"| cs_CameraSafety_lost_view
  cm_draw_grid --> cm_GroundProjector_to_pixel
  cs_CameraSafety_show_view --> cs_CameraSafety_image_msg
  cs_CameraSafety_image_msg -.-> t_img
  cs_CameraSafety_show_view -.-> x_window
  cs_CameraSafety_cloud -.-> t_obs
  cs_CameraSafety_cloud -.-> t_free
  cs_CameraSafety_step_once -.-> t_alive
  t_obs -.-> x_nav2
  t_free -.-> x_nav2
  t_alive -.-> sb_SerialBridge_on_cam
  class sb_SerialBridge_on_cam func
  class cm_open_camera,cm_CameraThread_init,cm_CameraThread_run,cm_CameraThread_latest,cm_CameraThread_stop,cm_GroundProjector_init,cm_GroundProjector_to_ground,cm_GroundProjector_to_pixel,cm_GroundProjector_row_at_distance,cm_draw_grid,cm_load_calibration,cm_solve_tilt_focal func
  class cc_main func
  class cs_CameraSafety_init,cs_CameraSafety_publish_camera_tf,cs_CameraSafety_floor_contacts,cs_CameraSafety_cloud,cs_CameraSafety_image_msg,cs_CameraSafety_step_once,cs_CameraSafety_lost_view,cs_CameraSafety_show_view,cs_main func
  class pc_FloorSegmenter_init,pc_FloorSegmenter_segment,pc_FloorSegmenter_labeled_view func
  classDef func fill:#e3f2fd,stroke:#1565c0,color:#000
  classDef old fill:#eeeeee,stroke:#757575,color:#000
  classDef ino fill:#fce4ec,stroke:#ad1457,color:#000
  classDef topic fill:#fff9c4,stroke:#f9a825,color:#000
  classDef hw fill:#ffccbc,stroke:#d84315,color:#000
  classDef ext fill:#e1bee7,stroke:#6a1b9a,color:#000
  classDef file fill:#c8e6c9,stroke:#2e7d32,color:#000
```

## 05. Perception AI: picture to floor mask

```mermaid
flowchart LR
  subgraph G_cs["src/robot_nav/robot_nav/camera_safety.py"]
    cs_CameraSafety_init["<b>CameraSafety.__init__()</b><br/>load calibration, AI, camera"]
    cs_CameraSafety_step_once["<b>CameraSafety.step_once()</b><br/>process one frame"]
  end
  subgraph G_pc["laptop/perception.py"]
    pc_cfg["<b>_cfg()</b><br/>read a setting"]
    pc_FloorColorModel_init["<b>FloorColorModel.__init__()</b><br/>no colours yet"]
    pc_FloorColorModel_reset["<b>FloorColorModel.reset()</b><br/>forget colours"]
    pc_FloorColorModel_ready["<b>FloorColorModel.ready()</b><br/>is a colour trusted?"]
    pc_FloorColorModel_dist["<b>FloorColorModel._dist()</b><br/>colour difference"]
    pc_FloorColorModel_update["<b>FloorColorModel.update()</b><br/>learn floor colours"]
    pc_FloorColorModel_match["<b>FloorColorModel.match()</b><br/>compare pixels to floor colours"]
    pc_FloorSegmenter_init["<b>FloorSegmenter.__init__()</b><br/>load SegFormer AI"]
    pc_FloorSegmenter_reset["<b>FloorSegmenter.reset()</b><br/>forget old frames"]
    pc_FloorSegmenter_set_turning["<b>FloorSegmenter.set_turning()</b><br/>robot is spinning or not"]
    pc_FloorSegmenter_alpha["<b>FloorSegmenter._alpha()</b><br/>choose smoothing amount"]
    pc_FloorSegmenter_smooth["<b>FloorSegmenter._smooth()</b><br/>mix new and old frames"]
    pc_FloorSegmenter_largest_component["<b>FloorSegmenter._largest_component()</b><br/>keep biggest floor area"]
    pc_FloorSegmenter_drop_small["<b>FloorSegmenter._drop_small()</b><br/>remove small spots"]
    pc_FloorSegmenter_update_danger_state["<b>FloorSegmenter._update_danger_state()</b><br/>is a person close?"]
    pc_FloorSegmenter_up["<b>FloorSegmenter._up()</b><br/>enlarge AI result"]
    pc_FloorSegmenter_class_prob["<b>FloorSegmenter._class_prob()</b><br/>add class probabilities"]
    pc_FloorSegmenter_below_floor_line["<b>FloorSegmenter._below_floor_line()</b><br/>block floor from climbing walls"]
    pc_FloorSegmenter_color_step["<b>FloorSegmenter._color_step()</b><br/>colour check"]
    pc_FloorSegmenter_segment["<b>FloorSegmenter.segment()</b><br/>MAIN: picture to floor mask"]
    pc_FloorSegmenter_labeled_view["<b>FloorSegmenter.labeled_view()</b><br/>coloured view with labels"]
    pc_FloorSegmenter_debug_image["<b>FloorSegmenter.debug_image()</b><br/>debug colour view"]
  end
  f_cfg[("laptop/config.py")]:::file
  x_gpu[["SegFormer AI model on GPU"]]:::ext
  cs_CameraSafety_init --> pc_FloorSegmenter_init
  cs_CameraSafety_step_once -->|"picture"| pc_FloorSegmenter_segment
  pc_FloorSegmenter_segment -.->|"floor and danger masks"| cs_CameraSafety_step_once
  cs_CameraSafety_step_once --> pc_FloorSegmenter_labeled_view
  f_cfg -.->|"settings"| pc_cfg
  pc_FloorSegmenter_init -->|"loads"| x_gpu
  pc_FloorSegmenter_init --> pc_FloorColorModel_init
  pc_FloorSegmenter_init --> pc_FloorSegmenter_reset
  pc_FloorSegmenter_init --> pc_cfg
  pc_FloorSegmenter_reset --> pc_FloorColorModel_reset
  pc_FloorSegmenter_segment -->|"runs AI"| x_gpu
  pc_FloorSegmenter_segment --> pc_FloorSegmenter_class_prob
  pc_FloorSegmenter_segment --> pc_FloorSegmenter_smooth
  pc_FloorSegmenter_segment --> pc_FloorSegmenter_up
  pc_FloorSegmenter_segment --> pc_FloorSegmenter_color_step
  pc_FloorSegmenter_segment --> pc_FloorSegmenter_largest_component
  pc_FloorSegmenter_segment --> pc_FloorSegmenter_update_danger_state
  pc_FloorSegmenter_segment --> pc_cfg
  pc_FloorSegmenter_smooth --> pc_FloorSegmenter_alpha
  pc_FloorSegmenter_set_turning -.->|"turning flag"| pc_FloorSegmenter_alpha
  pc_FloorSegmenter_alpha --> pc_cfg
  pc_FloorSegmenter_color_step --> pc_FloorColorModel_update
  pc_FloorSegmenter_color_step --> pc_FloorColorModel_match
  pc_FloorSegmenter_color_step --> pc_FloorColorModel_ready
  pc_FloorSegmenter_color_step --> pc_FloorSegmenter_below_floor_line
  pc_FloorSegmenter_color_step --> pc_FloorSegmenter_alpha
  pc_FloorSegmenter_color_step --> pc_FloorSegmenter_drop_small
  pc_FloorSegmenter_color_step --> pc_cfg
  pc_FloorColorModel_update --> pc_FloorColorModel_dist
  pc_FloorColorModel_update --> pc_cfg
  pc_FloorSegmenter_below_floor_line --> pc_cfg
  pc_FloorSegmenter_update_danger_state --> pc_cfg
  pc_FloorSegmenter_segment -.->|"debug layers"| pc_FloorSegmenter_debug_image
  pc_FloorSegmenter_segment -.->|"debug layers"| pc_FloorSegmenter_labeled_view
  class cs_CameraSafety_init,cs_CameraSafety_step_once func
  class pc_cfg,pc_FloorColorModel_init,pc_FloorColorModel_reset,pc_FloorColorModel_ready,pc_FloorColorModel_dist,pc_FloorColorModel_update,pc_FloorColorModel_match,pc_FloorSegmenter_init,pc_FloorSegmenter_reset,pc_FloorSegmenter_set_turning,pc_FloorSegmenter_alpha,pc_FloorSegmenter_smooth,pc_FloorSegmenter_largest_component,pc_FloorSegmenter_drop_small,pc_FloorSegmenter_update_danger_state,pc_FloorSegmenter_up,pc_FloorSegmenter_class_prob,pc_FloorSegmenter_below_floor_line,pc_FloorSegmenter_color_step,pc_FloorSegmenter_segment,pc_FloorSegmenter_labeled_view,pc_FloorSegmenter_debug_image func
  classDef func fill:#e3f2fd,stroke:#1565c0,color:#000
  classDef old fill:#eeeeee,stroke:#757575,color:#000
  classDef ino fill:#fce4ec,stroke:#ad1457,color:#000
  classDef topic fill:#fff9c4,stroke:#f9a825,color:#000
  classDef hw fill:#ffccbc,stroke:#d84315,color:#000
  classDef ext fill:#e1bee7,stroke:#6a1b9a,color:#000
  classDef file fill:#c8e6c9,stroke:#2e7d32,color:#000
```

## 06. Rooms: go to a room

```mermaid
flowchart LR
  subgraph G_rm["src/robot_nav/robot_nav/rooms.py"]
    rm_load["<b>load()</b><br/>read rooms.yaml"]
    rm_save["<b>save()</b><br/>write rooms.yaml"]
    rm_get["<b>get()</b><br/>find a room by name"]
    rm_current_pose["<b>current_pose()</b><br/>where is the robot now"]
    rm_fill_pose["<b>fill_pose()</b><br/>room to ROS pose"]
    rm_start["<b>start()</b><br/>set AMCL start position"]
    rm_go["<b>go()</b><br/>send goal to Nav2"]
    rm_go_feedback["<b>go.feedback()</b><br/>print distance left"]
    rm_main["<b>main()</b><br/>read the command typed"]
  end
  x_user{{"You: keyboard and mouse"}}:::hw
  f_rooms[("maps/rooms.yaml")]:::file
  t_tf(["TF: map, odom, base_link, laser"]):::topic
  t_init(["/initialpose"]):::topic
  x_amcl[["AMCL: where am I on the map"]]:::ext
  t_goal(["navigate_to_pose action"]):::topic
  x_nav2[["Nav2: planner and controller"]]:::ext
  t_cmd(["/cmd_vel"]):::topic
  x_user -->|"rooms add, list, remove, start, go"| rm_main
  rm_main --> rm_load
  rm_main -->|"remove, start, go"| rm_get
  rm_main -->|"add"| rm_current_pose
  rm_main -->|"add, remove"| rm_save
  rm_main -->|"start"| rm_start
  rm_main -->|"go"| rm_go
  f_rooms -.-> rm_load
  rm_save -.-> f_rooms
  t_tf -.->|"map to base_link"| rm_current_pose
  rm_start --> rm_fill_pose
  rm_go --> rm_fill_pose
  rm_start -.-> t_init
  t_init -.-> x_amcl
  rm_go -.-> t_goal
  t_goal -.-> x_nav2
  x_nav2 -.->|"distance left"| rm_go_feedback
  x_nav2 -.->|"ARRIVED or FAILED"| rm_go
  t_tf -.-> x_nav2
  x_nav2 -.-> t_cmd
  class rm_load,rm_save,rm_get,rm_current_pose,rm_fill_pose,rm_start,rm_go,rm_go_feedback,rm_main func
  classDef func fill:#e3f2fd,stroke:#1565c0,color:#000
  classDef old fill:#eeeeee,stroke:#757575,color:#000
  classDef ino fill:#fce4ec,stroke:#ad1457,color:#000
  classDef topic fill:#fff9c4,stroke:#f9a825,color:#000
  classDef hw fill:#ffccbc,stroke:#d84315,color:#000
  classDef ext fill:#e1bee7,stroke:#6a1b9a,color:#000
  classDef file fill:#c8e6c9,stroke:#2e7d32,color:#000
```

## 07. Old camera-only robot and diagnose (not used now)

```mermaid
flowchart LR
  subgraph G_pc["laptop/perception.py"]
    pc_FloorSegmenter_init["<b>FloorSegmenter.__init__()</b><br/>load SegFormer AI"]
    pc_FloorSegmenter_reset["<b>FloorSegmenter.reset()</b><br/>forget old frames"]
    pc_FloorSegmenter_set_turning["<b>FloorSegmenter.set_turning()</b><br/>robot is spinning or not"]
    pc_FloorSegmenter_segment["<b>FloorSegmenter.segment()</b><br/>MAIN: picture to floor mask"]
    pc_FloorSegmenter_labeled_view["<b>FloorSegmenter.labeled_view()</b><br/>coloured view with labels"]
    pc_FloorSegmenter_debug_image["<b>FloorSegmenter.debug_image()</b><br/>debug colour view"]
  end
  subgraph G_mn["laptop/main.py"]
    mn_StuckDetector_init["<b>StuckDetector.__init__()</b><br/>create detector"]
    mn_StuckDetector_reset["<b>StuckDetector.reset()</b><br/>clear history"]
    mn_StuckDetector_small["<b>StuckDetector._small()</b><br/>small grey picture"]
    mn_StuckDetector_update["<b>StuckDetector.update()</b><br/>is robot stuck?"]
    mn_DarkDetector_init["<b>DarkDetector.__init__()</b><br/>create detector"]
    mn_DarkDetector_update["<b>DarkDetector.update()</b><br/>is it too dark?"]
    mn_draw["<b>draw()</b><br/>draw status"]
    mn_open_camera["<b>open_camera()</b><br/>open camera"]
    mn_main["<b>main()</b><br/>old main loop"]
  end
  subgraph G_pl["laptop/planner.py"]
    pl_cfg["<b>_cfg()</b><br/>read a setting"]
    pl_Planner_init["<b>Planner.__init__()</b><br/>create planner"]
    pl_Planner_reset["<b>Planner.reset()</b><br/>forget old decisions"]
    pl_Planner_reset_target["<b>Planner.reset_target()</b><br/>forget old direction"]
    pl_Planner_blocked_result["<b>Planner._blocked_result()</b><br/>answer: no way forward"]
    pl_Planner_free_distance_m["<b>Planner._free_distance_m()</b><br/>free space in metres"]
    pl_Planner_plan["<b>Planner.plan()</b><br/>MAIN: floor mask to direction"]
    pl_draw_plan["<b>draw_plan()</b><br/>draw plan (never called)"]
    pl_plan["<b>plan()</b><br/>shortcut (never called)"]
    pl_reset["<b>reset()</b><br/>shortcut (never called)"]
  end
  subgraph G_ct["laptop/controller.py"]
    ct_clip["<b>_clip()</b><br/>limit a number"]
    ct_Controller_init["<b>Controller.__init__()</b><br/>create controller"]
    ct_Controller_reset["<b>Controller.reset()</b><br/>starting values"]
    ct_Controller_spin["<b>Controller._spin()</b><br/>spin in pulses"]
    ct_Controller_drive["<b>Controller._drive()</b><br/>forward and steer"]
    ct_Controller_note_block["<b>Controller._note_block()</b><br/>remember a block"]
    ct_Controller_start_scan["<b>Controller._start_scan()</b><br/>start searching for space"]
    ct_Controller_end_scan["<b>Controller._end_scan()</b><br/>space found, drive on"]
    ct_Controller_command["<b>Controller.command()</b><br/>MAIN: decide wheel speeds"]
  end
  subgraph G_es["laptop/esp32_client.py"]
    es_find_port["<b>find_port()</b><br/>find USB port"]
    es_Esp32Client_init["<b>Esp32Client.__init__()</b><br/>open USB"]
    es_Esp32Client_send["<b>Esp32Client.send()</b><br/>send M left right"]
    es_Esp32Client_stop["<b>Esp32Client.stop()</b><br/>send S"]
    es_Esp32Client_close["<b>Esp32Client.close()</b><br/>stop and close"]
  end
  subgraph G_dg["laptop/diagnose.py"]
    dg_main["<b>main()</b><br/>test vision, no motors"]
  end
  subgraph G_rc["esp32/robot_controller/robot_controller.ino"]
    rc_loop["<b>loop()</b><br/>read USB, 0.5 s watchdog"]
  end
  x_cam{{"USB camera"}}:::hw
  x_window[["Screen window"]]:::ext
  f_png[("diagnose.png")]:::file
  x_cam -.-> mn_open_camera
  mn_main --> mn_open_camera
  mn_main --> pc_FloorSegmenter_init
  mn_main --> ct_Controller_init
  mn_main --> pl_Planner_init
  mn_main --> mn_StuckDetector_init
  mn_main --> mn_DarkDetector_init
  mn_main --> es_Esp32Client_init
  mn_main -->|"1 picture"| pc_FloorSegmenter_segment
  mn_main -->|"2 floor mask"| pl_Planner_plan
  mn_main -->|"3 checks"| mn_DarkDetector_update
  mn_main -->|"3 checks"| mn_StuckDetector_update
  mn_main -->|"4 plan"| ct_Controller_command
  mn_main --> pc_FloorSegmenter_set_turning
  mn_main --> pl_Planner_reset_target
  mn_main -->|"5 wheel speeds"| es_Esp32Client_send
  mn_main --> es_Esp32Client_stop
  mn_main --> es_Esp32Client_close
  mn_main -->|"6 show"| mn_draw
  mn_main -->|"6 show"| pc_FloorSegmenter_labeled_view
  mn_main -->|"g key"| ct_Controller_reset
  mn_main -->|"g key"| pc_FloorSegmenter_reset
  mn_main -->|"g key"| pl_Planner_reset
  mn_main -->|"g key"| mn_StuckDetector_reset
  mn_StuckDetector_init --> mn_StuckDetector_reset
  mn_StuckDetector_update --> mn_StuckDetector_reset
  mn_StuckDetector_update --> mn_StuckDetector_small
  mn_draw -.-> x_window
  pl_Planner_init --> pl_Planner_reset
  pl_Planner_plan --> pl_cfg
  pl_Planner_plan --> pl_Planner_blocked_result
  pl_Planner_plan --> pl_Planner_free_distance_m
  pl_Planner_free_distance_m --> pl_cfg
  pl_plan --> pl_Planner_plan
  pl_reset --> pl_Planner_reset
  pl_Planner_plan -.->|"result, if called"| pl_draw_plan
  ct_Controller_init --> ct_Controller_reset
  ct_Controller_command --> ct_Controller_start_scan
  ct_Controller_command --> ct_Controller_end_scan
  ct_Controller_command --> ct_Controller_spin
  ct_Controller_command --> ct_Controller_drive
  ct_Controller_command --> ct_Controller_note_block
  ct_Controller_command --> ct_clip
  ct_Controller_start_scan --> ct_Controller_note_block
  ct_Controller_drive --> ct_clip
  es_Esp32Client_init --> es_find_port
  es_Esp32Client_close --> es_Esp32Client_stop
  es_Esp32Client_send -.->|"USB M left right"| rc_loop
  es_Esp32Client_stop -.->|"USB S"| rc_loop
  dg_main --> mn_open_camera
  dg_main --> pc_FloorSegmenter_init
  dg_main --> pl_Planner_init
  dg_main --> ct_Controller_init
  dg_main --> mn_DarkDetector_init
  dg_main --> pc_FloorSegmenter_segment
  dg_main --> pl_Planner_plan
  dg_main --> ct_Controller_command
  dg_main --> mn_DarkDetector_update
  dg_main --> pc_FloorSegmenter_debug_image
  dg_main -.-> f_png
  class pc_FloorSegmenter_init,pc_FloorSegmenter_reset,pc_FloorSegmenter_set_turning,pc_FloorSegmenter_segment,pc_FloorSegmenter_labeled_view,pc_FloorSegmenter_debug_image func
  class mn_StuckDetector_init,mn_StuckDetector_reset,mn_StuckDetector_small,mn_StuckDetector_update,mn_DarkDetector_init,mn_DarkDetector_update,mn_draw,mn_open_camera,mn_main old
  class pl_cfg,pl_Planner_init,pl_Planner_reset,pl_Planner_reset_target,pl_Planner_blocked_result,pl_Planner_free_distance_m,pl_Planner_plan,pl_draw_plan,pl_plan,pl_reset old
  class ct_clip,ct_Controller_init,ct_Controller_reset,ct_Controller_spin,ct_Controller_drive,ct_Controller_note_block,ct_Controller_start_scan,ct_Controller_end_scan,ct_Controller_command old
  class es_find_port,es_Esp32Client_init,es_Esp32Client_send,es_Esp32Client_stop,es_Esp32Client_close old
  class dg_main old
  class rc_loop ino
  classDef func fill:#e3f2fd,stroke:#1565c0,color:#000
  classDef old fill:#eeeeee,stroke:#757575,color:#000
  classDef ino fill:#fce4ec,stroke:#ad1457,color:#000
  classDef topic fill:#fff9c4,stroke:#f9a825,color:#000
  classDef hw fill:#ffccbc,stroke:#d84315,color:#000
  classDef ext fill:#e1bee7,stroke:#6a1b9a,color:#000
  classDef file fill:#c8e6c9,stroke:#2e7d32,color:#000
```

## 08. Wi-Fi motor tuner (separate ESP32 program)

```mermaid
flowchart LR
  subgraph G_wt["esp32/wifi_tuner/wifi_tuner.ino"]
    wt_stopMotors["<b>stopMotors()</b><br/>all power off"]
    wt_drive["<b>drive()</b><br/>set direction and power"]
    wt_applyKey["<b>applyKey()</b><br/>button to movement"]
    wt_handleCmd["<b>handleCmd()</b><br/>web: move"]
    wt_valuesJson["<b>valuesJson()</b><br/>values as text"]
    wt_handleSet["<b>handleSet()</b><br/>web: change power"]
    wt_handleGet["<b>handleGet()</b><br/>web: read power"]
    wt_handleSave["<b>handleSave()</b><br/>web: save power"]
    wt_handleRoot["<b>handleRoot()</b><br/>web: show page"]
    wt_setup["<b>setup()</b><br/>start Wi-Fi and server"]
    wt_loop["<b>loop()</b><br/>answer web, 0.5 s watchdog"]
    wt_js_showCode["<b>JS showCode()</b><br/>show values as code"]
    wt_js_sendSet["<b>JS sendSet()</b><br/>send slider values"]
    wt_js_startHold["<b>JS startHold()</b><br/>button pressed"]
    wt_js_stopHold["<b>JS stopHold()</b><br/>button released"]
  end
  x_phone{{"Phone browser"}}:::hw
  f_flash[("ESP32 flash memory")]:::file
  x_motors{{"Left and right motors"}}:::hw
  x_phone -->|"press button"| wt_js_startHold
  x_phone -->|"release button"| wt_js_stopHold
  x_phone -->|"open page"| wt_handleRoot
  x_phone -->|"move slider"| wt_js_sendSet
  x_phone -->|"move slider"| wt_js_showCode
  x_phone -->|"page loads"| wt_handleGet
  x_phone -->|"SAVE button"| wt_handleSave
  wt_js_startHold --> wt_js_stopHold
  wt_js_startHold -.->|"/cmd"| wt_handleCmd
  wt_js_stopHold -.->|"/cmd k=x"| wt_handleCmd
  wt_js_sendSet -.->|"/set"| wt_handleSet
  wt_handleCmd --> wt_applyKey
  wt_applyKey --> wt_drive
  wt_applyKey --> wt_stopMotors
  wt_handleSet --> wt_valuesJson
  wt_handleGet --> wt_valuesJson
  wt_handleSave -.-> f_flash
  f_flash -.->|"saved values"| wt_setup
  wt_setup --> wt_stopMotors
  wt_setup -->|"then repeats"| wt_loop
  wt_loop -->|"web request"| wt_handleRoot
  wt_loop -->|"web request"| wt_handleCmd
  wt_loop -->|"web request"| wt_handleSet
  wt_loop -->|"web request"| wt_handleGet
  wt_loop -->|"web request"| wt_handleSave
  wt_loop -->|"0.5 s no command"| wt_stopMotors
  wt_drive -.-> x_motors
  wt_stopMotors -.-> x_motors
  class wt_stopMotors,wt_drive,wt_applyKey,wt_handleCmd,wt_valuesJson,wt_handleSet,wt_handleGet,wt_handleSave,wt_handleRoot,wt_setup,wt_loop,wt_js_showCode,wt_js_sendSet,wt_js_startHold,wt_js_stopHold old
  classDef func fill:#e3f2fd,stroke:#1565c0,color:#000
  classDef old fill:#eeeeee,stroke:#757575,color:#000
  classDef ino fill:#fce4ec,stroke:#ad1457,color:#000
  classDef topic fill:#fff9c4,stroke:#f9a825,color:#000
  classDef hw fill:#ffccbc,stroke:#d84315,color:#000
  classDef ext fill:#e1bee7,stroke:#6a1b9a,color:#000
  classDef file fill:#c8e6c9,stroke:#2e7d32,color:#000
```

## Everything in one chart

```mermaid
flowchart LR
  subgraph G_sb["src/robot_nav/robot_nav/serial_bridge.py"]
    sb_twist_to_wheels["<b>twist_to_wheels()</b><br/>speed to wheel values"]
    sb_lift["<b>lift()</b><br/>add power so motors do not stall"]
    sb_ramp["<b>ramp()</b><br/>smooth speed change"]
    sb_SerialBridge_init["<b>SerialBridge.__init__()</b><br/>read settings, start 50 Hz timer"]
    sb_SerialBridge_open["<b>SerialBridge.open()</b><br/>open USB port"]
    sb_SerialBridge_write["<b>SerialBridge.write()</b><br/>send text to ESP32"]
    sb_SerialBridge_close["<b>SerialBridge.close()</b><br/>close USB, retry in 1 s"]
    sb_SerialBridge_hard_stop["<b>SerialBridge.hard_stop()</b><br/>speed 0, send S"]
    sb_SerialBridge_on_cmd["<b>SerialBridge.on_cmd()</b><br/>receive speed command"]
    sb_SerialBridge_on_cam["<b>SerialBridge.on_cam()</b><br/>receive camera alive signal"]
    sb_SerialBridge_tick["<b>SerialBridge.tick()</b><br/>main loop 50 Hz"]
    sb_SerialBridge_shutdown["<b>SerialBridge.shutdown()</b><br/>stop motors at exit"]
    sb_main["<b>main()</b><br/>start node"]
  end
  subgraph G_tp["src/robot_nav/robot_nav/teleop.py"]
    tp_wheels_for["<b>wheels_for()</b><br/>keys to wheel speeds"]
    tp_Teleop_init["<b>Teleop.__init__()</b><br/>open window, start 20 Hz timer"]
    tp_Teleop_publish["<b>Teleop.publish()</b><br/>wheel speeds to /cmd_vel"]
    tp_Teleop_tick["<b>Teleop.tick()</b><br/>read keyboard"]
    tp_Teleop_draw["<b>Teleop.draw()</b><br/>draw window"]
    tp_main["<b>main()</b><br/>start node"]
  end
  subgraph G_sf["src/robot_nav/robot_nav/scan_filter.py"]
    sf_ScanFilter_init["<b>ScanFilter.__init__()</b><br/>set up topics and TF"]
    sf_ScanFilter_rear_in_laser["<b>ScanFilter.rear_in_laser()</b><br/>find the rear angle"]
    sf_ScanFilter_on_scan["<b>ScanFilter.on_scan()</b><br/>filter or pass each scan"]
    sf_main["<b>main()</b><br/>start node"]
  end
  subgraph G_cal["src/robot_nav/robot_nav/calibrate.py"]
    cal_yaw_of["<b>yaw_of()</b><br/>quaternion to angle"]
    cal_Calibrate_init["<b>Calibrate.__init__()</b><br/>read robot.yaml, set up topics"]
    cal_Calibrate_on_odom["<b>Calibrate.on_odom()</b><br/>save x, y, angle"]
    cal_Calibrate_wait["<b>Calibrate.wait()</b><br/>send one speed for some time"]
    cal_Calibrate_run_test["<b>Calibrate.run_test()</b><br/>drive and measure"]
    cal_main["<b>main()</b><br/>run both tests, print results"]
  end
  subgraph G_cm["src/robot_nav/robot_nav/camera.py"]
    cm_open_camera["<b>open_camera()</b><br/>open camera device"]
    cm_CameraThread_init["<b>CameraThread.__init__()</b><br/>start camera thread"]
    cm_CameraThread_run["<b>CameraThread.run()</b><br/>read frames nonstop"]
    cm_CameraThread_latest["<b>CameraThread.latest()</b><br/>give newest frame and age"]
    cm_CameraThread_stop["<b>CameraThread.stop()</b><br/>stop thread"]
    cm_GroundProjector_init["<b>GroundProjector.__init__()</b><br/>save camera geometry"]
    cm_GroundProjector_to_ground["<b>GroundProjector.to_ground()</b><br/>pixel to metres"]
    cm_GroundProjector_to_pixel["<b>GroundProjector.to_pixel()</b><br/>metres to pixel"]
    cm_GroundProjector_row_at_distance["<b>GroundProjector.row_at_distance()</b><br/>distance to image row"]
    cm_draw_grid["<b>draw_grid()</b><br/>draw yellow distance lines"]
    cm_load_calibration["<b>load_calibration()</b><br/>read calibration file"]
    cm_solve_tilt_focal["<b>solve_tilt_focal()</b><br/>find tilt and focal length"]
  end
  subgraph G_cc["src/robot_nav/robot_nav/camera_calibrate.py"]
    cc_main["<b>main()</b><br/>click marks, solve, save"]
  end
  subgraph G_cs["src/robot_nav/robot_nav/camera_safety.py"]
    cs_CameraSafety_init["<b>CameraSafety.__init__()</b><br/>load calibration, AI, camera"]
    cs_CameraSafety_publish_camera_tf["<b>CameraSafety.publish_camera_tf()</b><br/>publish camera position"]
    cs_CameraSafety_floor_contacts["<b>CameraSafety.floor_contacts()</b><br/>find where floor ends"]
    cs_CameraSafety_cloud["<b>CameraSafety.cloud()</b><br/>points to PointCloud2"]
    cs_CameraSafety_image_msg["<b>CameraSafety.image_msg()</b><br/>picture to ROS Image"]
    cs_CameraSafety_step_once["<b>CameraSafety.step_once()</b><br/>process one frame"]
    cs_CameraSafety_lost_view["<b>CameraSafety.lost_view()</b><br/>camera lost picture"]
    cs_CameraSafety_show_view["<b>CameraSafety.show_view()</b><br/>publish and show picture"]
    cs_main["<b>main()</b><br/>start node and loop"]
  end
  subgraph G_rm["src/robot_nav/robot_nav/rooms.py"]
    rm_load["<b>load()</b><br/>read rooms.yaml"]
    rm_save["<b>save()</b><br/>write rooms.yaml"]
    rm_get["<b>get()</b><br/>find a room by name"]
    rm_current_pose["<b>current_pose()</b><br/>where is the robot now"]
    rm_fill_pose["<b>fill_pose()</b><br/>room to ROS pose"]
    rm_start["<b>start()</b><br/>set AMCL start position"]
    rm_go["<b>go()</b><br/>send goal to Nav2"]
    rm_go_feedback["<b>go.feedback()</b><br/>print distance left"]
    rm_main["<b>main()</b><br/>read the command typed"]
  end
  subgraph G_sm["src/robot_nav/robot_nav/save_map.py"]
    sm_main["<b>main()</b><br/>save map files"]
  end
  subgraph G_lc["src/robot_nav/robot_nav/launch_common.py"]
    lc_robot_base["<b>robot_base()</b><br/>start shared nodes"]
  end
  subgraph G_mp["src/robot_nav/launch/mapping.launch.py"]
    mp_generate_launch_description["<b>generate_launch_description()</b><br/>start mapping mode"]
  end
  subgraph G_nv["src/robot_nav/launch/navigation.launch.py"]
    nv_generate_launch_description["<b>generate_launch_description()</b><br/>start navigation mode"]
  end
  subgraph G_pc["laptop/perception.py"]
    pc_cfg["<b>_cfg()</b><br/>read a setting"]
    pc_FloorColorModel_init["<b>FloorColorModel.__init__()</b><br/>no colours yet"]
    pc_FloorColorModel_reset["<b>FloorColorModel.reset()</b><br/>forget colours"]
    pc_FloorColorModel_ready["<b>FloorColorModel.ready()</b><br/>is a colour trusted?"]
    pc_FloorColorModel_dist["<b>FloorColorModel._dist()</b><br/>colour difference"]
    pc_FloorColorModel_update["<b>FloorColorModel.update()</b><br/>learn floor colours"]
    pc_FloorColorModel_match["<b>FloorColorModel.match()</b><br/>compare pixels to floor colours"]
    pc_FloorSegmenter_init["<b>FloorSegmenter.__init__()</b><br/>load SegFormer AI"]
    pc_FloorSegmenter_reset["<b>FloorSegmenter.reset()</b><br/>forget old frames"]
    pc_FloorSegmenter_set_turning["<b>FloorSegmenter.set_turning()</b><br/>robot is spinning or not"]
    pc_FloorSegmenter_alpha["<b>FloorSegmenter._alpha()</b><br/>choose smoothing amount"]
    pc_FloorSegmenter_smooth["<b>FloorSegmenter._smooth()</b><br/>mix new and old frames"]
    pc_FloorSegmenter_largest_component["<b>FloorSegmenter._largest_component()</b><br/>keep biggest floor area"]
    pc_FloorSegmenter_drop_small["<b>FloorSegmenter._drop_small()</b><br/>remove small spots"]
    pc_FloorSegmenter_update_danger_state["<b>FloorSegmenter._update_danger_state()</b><br/>is a person close?"]
    pc_FloorSegmenter_up["<b>FloorSegmenter._up()</b><br/>enlarge AI result"]
    pc_FloorSegmenter_class_prob["<b>FloorSegmenter._class_prob()</b><br/>add class probabilities"]
    pc_FloorSegmenter_below_floor_line["<b>FloorSegmenter._below_floor_line()</b><br/>block floor from climbing walls"]
    pc_FloorSegmenter_color_step["<b>FloorSegmenter._color_step()</b><br/>colour check"]
    pc_FloorSegmenter_segment["<b>FloorSegmenter.segment()</b><br/>MAIN: picture to floor mask"]
    pc_FloorSegmenter_labeled_view["<b>FloorSegmenter.labeled_view()</b><br/>coloured view with labels"]
    pc_FloorSegmenter_debug_image["<b>FloorSegmenter.debug_image()</b><br/>debug colour view"]
  end
  subgraph G_mn["laptop/main.py"]
    mn_StuckDetector_init["<b>StuckDetector.__init__()</b><br/>create detector"]
    mn_StuckDetector_reset["<b>StuckDetector.reset()</b><br/>clear history"]
    mn_StuckDetector_small["<b>StuckDetector._small()</b><br/>small grey picture"]
    mn_StuckDetector_update["<b>StuckDetector.update()</b><br/>is robot stuck?"]
    mn_DarkDetector_init["<b>DarkDetector.__init__()</b><br/>create detector"]
    mn_DarkDetector_update["<b>DarkDetector.update()</b><br/>is it too dark?"]
    mn_draw["<b>draw()</b><br/>draw status"]
    mn_open_camera["<b>open_camera()</b><br/>open camera"]
    mn_main["<b>main()</b><br/>old main loop"]
  end
  subgraph G_pl["laptop/planner.py"]
    pl_cfg["<b>_cfg()</b><br/>read a setting"]
    pl_Planner_init["<b>Planner.__init__()</b><br/>create planner"]
    pl_Planner_reset["<b>Planner.reset()</b><br/>forget old decisions"]
    pl_Planner_reset_target["<b>Planner.reset_target()</b><br/>forget old direction"]
    pl_Planner_blocked_result["<b>Planner._blocked_result()</b><br/>answer: no way forward"]
    pl_Planner_free_distance_m["<b>Planner._free_distance_m()</b><br/>free space in metres"]
    pl_Planner_plan["<b>Planner.plan()</b><br/>MAIN: floor mask to direction"]
    pl_draw_plan["<b>draw_plan()</b><br/>draw plan (never called)"]
    pl_plan["<b>plan()</b><br/>shortcut (never called)"]
    pl_reset["<b>reset()</b><br/>shortcut (never called)"]
  end
  subgraph G_ct["laptop/controller.py"]
    ct_clip["<b>_clip()</b><br/>limit a number"]
    ct_Controller_init["<b>Controller.__init__()</b><br/>create controller"]
    ct_Controller_reset["<b>Controller.reset()</b><br/>starting values"]
    ct_Controller_spin["<b>Controller._spin()</b><br/>spin in pulses"]
    ct_Controller_drive["<b>Controller._drive()</b><br/>forward and steer"]
    ct_Controller_note_block["<b>Controller._note_block()</b><br/>remember a block"]
    ct_Controller_start_scan["<b>Controller._start_scan()</b><br/>start searching for space"]
    ct_Controller_end_scan["<b>Controller._end_scan()</b><br/>space found, drive on"]
    ct_Controller_command["<b>Controller.command()</b><br/>MAIN: decide wheel speeds"]
  end
  subgraph G_es["laptop/esp32_client.py"]
    es_find_port["<b>find_port()</b><br/>find USB port"]
    es_Esp32Client_init["<b>Esp32Client.__init__()</b><br/>open USB"]
    es_Esp32Client_send["<b>Esp32Client.send()</b><br/>send M left right"]
    es_Esp32Client_stop["<b>Esp32Client.stop()</b><br/>send S"]
    es_Esp32Client_close["<b>Esp32Client.close()</b><br/>stop and close"]
  end
  subgraph G_dg["laptop/diagnose.py"]
    dg_main["<b>main()</b><br/>test vision, no motors"]
  end
  subgraph G_rc["esp32/robot_controller/robot_controller.ino"]
    rc_stopMotors["<b>stopMotors()</b><br/>all power off"]
    rc_toPwm["<b>toPwm()</b><br/>value to PWM power"]
    rc_drive["<b>drive()</b><br/>set direction and power"]
    rc_handleLine["<b>handleLine()</b><br/>read M or S command"]
    rc_setup["<b>setup()</b><br/>runs once at start"]
    rc_loop["<b>loop()</b><br/>read USB, 0.5 s watchdog"]
  end
  subgraph G_wt["esp32/wifi_tuner/wifi_tuner.ino"]
    wt_stopMotors["<b>stopMotors()</b><br/>all power off"]
    wt_drive["<b>drive()</b><br/>set direction and power"]
    wt_applyKey["<b>applyKey()</b><br/>button to movement"]
    wt_handleCmd["<b>handleCmd()</b><br/>web: move"]
    wt_valuesJson["<b>valuesJson()</b><br/>values as text"]
    wt_handleSet["<b>handleSet()</b><br/>web: change power"]
    wt_handleGet["<b>handleGet()</b><br/>web: read power"]
    wt_handleSave["<b>handleSave()</b><br/>web: save power"]
    wt_handleRoot["<b>handleRoot()</b><br/>web: show page"]
    wt_setup["<b>setup()</b><br/>start Wi-Fi and server"]
    wt_loop["<b>loop()</b><br/>answer web, 0.5 s watchdog"]
    wt_js_showCode["<b>JS showCode()</b><br/>show values as code"]
    wt_js_sendSet["<b>JS sendSet()</b><br/>send slider values"]
    wt_js_startHold["<b>JS startHold()</b><br/>button pressed"]
    wt_js_stopHold["<b>JS stopHold()</b><br/>button released"]
  end
  x_user{{"You: keyboard and mouse"}}:::hw
  x_lidar{{"Lidar SLLIDAR C1"}}:::hw
  x_lasertf[["laser_tf: static transform"]]:::ext
  x_rf2o[["rf2o: lidar odometry"]]:::ext
  f_robot[("config/robot.yaml")]:::file
  x_slam[["slam_toolbox: makes map"]]:::ext
  x_rviz[["RViz"]]:::ext
  x_nav2[["Nav2: planner and controller"]]:::ext
  x_amcl[["AMCL: where am I on the map"]]:::ext
  x_mapsrv[["map_server"]]:::ext
  f_map[("maps/home.yaml + .pgm")]:::file
  t_scanraw(["/scan_raw"]):::topic
  t_tf(["TF: map, odom, base_link, laser"]):::topic
  t_scan(["/scan"]):::topic
  t_odom(["/odom_rf2o"]):::topic
  t_map(["/map"]):::topic
  f_pg[("maps/home.posegraph")]:::file
  t_cmd(["/cmd_vel"]):::topic
  x_window[["Screen window"]]:::ext
  t_alive(["/camera_safety/alive"]):::topic
  x_motors{{"Left and right motors"}}:::hw
  x_cam{{"USB camera"}}:::hw
  f_camcfg[("config/camera.yaml")]:::file
  f_cal[("calibration/camera.yaml")]:::file
  t_img(["/camera_safety/image"]):::topic
  t_obs(["/camera_safety/obstacles"]):::topic
  t_free(["/camera_safety/free"]):::topic
  f_cfg[("laptop/config.py")]:::file
  x_gpu[["SegFormer AI model on GPU"]]:::ext
  f_rooms[("maps/rooms.yaml")]:::file
  t_init(["/initialpose"]):::topic
  t_goal(["navigate_to_pose action"]):::topic
  f_png[("diagnose.png")]:::file
  x_phone{{"Phone browser"}}:::hw
  f_flash[("ESP32 flash memory")]:::file
  x_user -->|"ros2 launch mapping"| mp_generate_launch_description
  x_user -->|"ros2 launch navigation"| nv_generate_launch_description
  mp_generate_launch_description --> lc_robot_base
  nv_generate_launch_description -->|"camera=true"| lc_robot_base
  lc_robot_base -->|"lidar driver"| x_lidar
  lc_robot_base --> sf_main
  lc_robot_base --> x_lasertf
  lc_robot_base --> x_rf2o
  lc_robot_base --> sb_main
  lc_robot_base -->|"only if camera=true"| cs_main
  f_robot -.->|"settings"| lc_robot_base
  mp_generate_launch_description --> x_slam
  mp_generate_launch_description --> tp_main
  mp_generate_launch_description --> x_rviz
  nv_generate_launch_description --> x_nav2
  nv_generate_launch_description --> x_amcl
  nv_generate_launch_description --> x_mapsrv
  nv_generate_launch_description --> x_rviz
  nv_generate_launch_description -->|"only if teleop=true"| tp_main
  f_map -.-> x_mapsrv
  x_lidar -.-> t_scanraw
  sf_main --> sf_ScanFilter_init
  sf_ScanFilter_init -->|"subscribes"| sf_ScanFilter_on_scan
  t_scanraw -.-> sf_ScanFilter_on_scan
  sf_ScanFilter_on_scan -->|"if filter ON"| sf_ScanFilter_rear_in_laser
  x_lasertf -.->|"base_link to laser"| t_tf
  t_tf -.-> sf_ScanFilter_rear_in_laser
  sf_ScanFilter_on_scan -.-> t_scan
  t_scan -.-> x_rf2o
  t_scan -.-> x_slam
  t_scan -.-> x_amcl
  t_scan -.-> x_nav2
  x_rf2o -.-> t_odom
  x_rf2o -.->|"odom to base_link"| t_tf
  x_slam -.-> t_map
  x_slam -.->|"map to odom when mapping"| t_tf
  x_amcl -.->|"map to odom when navigating"| t_tf
  x_mapsrv -.-> t_map
  t_map -.-> x_amcl
  t_map -.-> x_nav2
  t_map -.-> sm_main
  sm_main -.-> f_map
  sm_main -.-> f_pg
  t_odom -.-> cal_Calibrate_on_odom
  t_odom -.-> x_nav2
  cal_main --> cal_Calibrate_init
  cal_main --> cal_Calibrate_run_test
  cal_main -->|"final stop"| cal_Calibrate_wait
  f_robot -.-> cal_Calibrate_init
  cal_Calibrate_init -->|"subscribes"| cal_Calibrate_on_odom
  cal_Calibrate_on_odom --> cal_yaw_of
  cal_Calibrate_on_odom -.->|"x, y, angle"| cal_Calibrate_run_test
  cal_Calibrate_run_test --> cal_Calibrate_wait
  cal_Calibrate_wait -.-> t_cmd
  x_user -.->|"WASD keys"| tp_Teleop_tick
  tp_main --> tp_Teleop_init
  tp_main -->|"final stop"| tp_Teleop_publish
  tp_Teleop_init -->|"timer 20 Hz"| tp_Teleop_tick
  tp_Teleop_tick --> tp_wheels_for
  tp_Teleop_tick --> tp_Teleop_publish
  tp_Teleop_tick --> tp_Teleop_draw
  tp_Teleop_draw -.-> x_window
  tp_Teleop_publish -.-> t_cmd
  x_nav2 -.-> t_cmd
  t_cmd -.-> sb_SerialBridge_on_cmd
  t_alive -.-> sb_SerialBridge_on_cam
  f_robot -.-> sb_SerialBridge_init
  f_robot -.-> tp_Teleop_init
  sb_main --> sb_SerialBridge_init
  sb_main --> sb_SerialBridge_shutdown
  sb_SerialBridge_init -->|"timer 50 Hz"| sb_SerialBridge_tick
  sb_SerialBridge_on_cmd --> sb_twist_to_wheels
  sb_SerialBridge_on_cmd -.->|"target speeds"| sb_SerialBridge_tick
  sb_SerialBridge_on_cam -.->|"camera ok?"| sb_SerialBridge_tick
  sb_SerialBridge_tick -->|"if USB closed"| sb_SerialBridge_open
  sb_SerialBridge_tick -->|"no command or no camera"| sb_SerialBridge_hard_stop
  sb_SerialBridge_tick --> sb_ramp
  sb_SerialBridge_tick --> sb_lift
  sb_SerialBridge_tick --> sb_SerialBridge_write
  sb_SerialBridge_open --> sb_SerialBridge_hard_stop
  sb_SerialBridge_hard_stop --> sb_SerialBridge_write
  sb_SerialBridge_write -->|"USB error"| sb_SerialBridge_close
  sb_SerialBridge_shutdown --> sb_SerialBridge_hard_stop
  sb_SerialBridge_shutdown --> sb_SerialBridge_close
  sb_SerialBridge_write -.->|"USB: M left right, or S"| rc_loop
  rc_setup --> rc_stopMotors
  rc_loop --> rc_handleLine
  rc_loop -->|"0.5 s no command"| rc_stopMotors
  rc_handleLine -->|"M"| rc_drive
  rc_handleLine -->|"S"| rc_stopMotors
  rc_drive --> rc_toPwm
  rc_drive -.->|"PWM"| x_motors
  rc_stopMotors -.->|"off"| x_motors
  x_cam -.->|"frames"| cm_CameraThread_run
  cm_CameraThread_init -->|"thread"| cm_CameraThread_run
  cm_CameraThread_run --> cm_open_camera
  cm_CameraThread_run -.->|"newest frame"| cm_CameraThread_latest
  x_user -.->|"clicks on floor marks"| cc_main
  f_camcfg -.-> cc_main
  f_camcfg -.-> cs_CameraSafety_init
  cc_main --> cm_CameraThread_init
  cc_main --> cm_CameraThread_latest
  cc_main --> cm_CameraThread_stop
  cc_main --> cm_solve_tilt_focal
  cc_main --> cm_GroundProjector_init
  cc_main --> cm_draw_grid
  cc_main -.->|"saves"| f_cal
  f_cal -.-> cm_load_calibration
  cs_main --> cs_CameraSafety_init
  cs_main --> cs_CameraSafety_step_once
  cs_main -->|"at exit"| cm_CameraThread_stop
  cs_CameraSafety_init --> cm_load_calibration
  cs_CameraSafety_init --> cm_GroundProjector_init
  cs_CameraSafety_init --> cm_GroundProjector_row_at_distance
  cs_CameraSafety_init --> cs_CameraSafety_publish_camera_tf
  cs_CameraSafety_init --> pc_FloorSegmenter_init
  cs_CameraSafety_init --> cm_CameraThread_init
  cs_CameraSafety_publish_camera_tf -.->|"base_link to camera"| t_tf
  cs_CameraSafety_step_once --> cm_CameraThread_latest
  cs_CameraSafety_step_once -->|"picture"| pc_FloorSegmenter_segment
  cs_CameraSafety_step_once --> cs_CameraSafety_floor_contacts
  cs_CameraSafety_step_once --> cm_GroundProjector_to_ground
  cs_CameraSafety_step_once --> cs_CameraSafety_cloud
  cs_CameraSafety_step_once --> pc_FloorSegmenter_labeled_view
  cs_CameraSafety_step_once --> cm_draw_grid
  cs_CameraSafety_step_once --> cs_CameraSafety_show_view
  cs_CameraSafety_step_once -->|"camera lost"| cs_CameraSafety_lost_view
  cm_draw_grid --> cm_GroundProjector_to_pixel
  cs_CameraSafety_show_view --> cs_CameraSafety_image_msg
  cs_CameraSafety_image_msg -.-> t_img
  cs_CameraSafety_show_view -.-> x_window
  cs_CameraSafety_cloud -.-> t_obs
  cs_CameraSafety_cloud -.-> t_free
  cs_CameraSafety_step_once -.-> t_alive
  t_obs -.-> x_nav2
  t_free -.-> x_nav2
  pc_FloorSegmenter_segment -.->|"floor and danger masks"| cs_CameraSafety_step_once
  f_cfg -.->|"settings"| pc_cfg
  pc_FloorSegmenter_init -->|"loads"| x_gpu
  pc_FloorSegmenter_init --> pc_FloorColorModel_init
  pc_FloorSegmenter_init --> pc_FloorSegmenter_reset
  pc_FloorSegmenter_init --> pc_cfg
  pc_FloorSegmenter_reset --> pc_FloorColorModel_reset
  pc_FloorSegmenter_segment -->|"runs AI"| x_gpu
  pc_FloorSegmenter_segment --> pc_FloorSegmenter_class_prob
  pc_FloorSegmenter_segment --> pc_FloorSegmenter_smooth
  pc_FloorSegmenter_segment --> pc_FloorSegmenter_up
  pc_FloorSegmenter_segment --> pc_FloorSegmenter_color_step
  pc_FloorSegmenter_segment --> pc_FloorSegmenter_largest_component
  pc_FloorSegmenter_segment --> pc_FloorSegmenter_update_danger_state
  pc_FloorSegmenter_segment --> pc_cfg
  pc_FloorSegmenter_smooth --> pc_FloorSegmenter_alpha
  pc_FloorSegmenter_set_turning -.->|"turning flag"| pc_FloorSegmenter_alpha
  pc_FloorSegmenter_alpha --> pc_cfg
  pc_FloorSegmenter_color_step --> pc_FloorColorModel_update
  pc_FloorSegmenter_color_step --> pc_FloorColorModel_match
  pc_FloorSegmenter_color_step --> pc_FloorColorModel_ready
  pc_FloorSegmenter_color_step --> pc_FloorSegmenter_below_floor_line
  pc_FloorSegmenter_color_step --> pc_FloorSegmenter_alpha
  pc_FloorSegmenter_color_step --> pc_FloorSegmenter_drop_small
  pc_FloorSegmenter_color_step --> pc_cfg
  pc_FloorColorModel_update --> pc_FloorColorModel_dist
  pc_FloorColorModel_update --> pc_cfg
  pc_FloorSegmenter_below_floor_line --> pc_cfg
  pc_FloorSegmenter_update_danger_state --> pc_cfg
  pc_FloorSegmenter_segment -.->|"debug layers"| pc_FloorSegmenter_debug_image
  pc_FloorSegmenter_segment -.->|"debug layers"| pc_FloorSegmenter_labeled_view
  x_user -->|"rooms add, list, remove, start, go"| rm_main
  rm_main --> rm_load
  rm_main -->|"remove, start, go"| rm_get
  rm_main -->|"add"| rm_current_pose
  rm_main -->|"add, remove"| rm_save
  rm_main -->|"start"| rm_start
  rm_main -->|"go"| rm_go
  f_rooms -.-> rm_load
  rm_save -.-> f_rooms
  t_tf -.->|"map to base_link"| rm_current_pose
  rm_start --> rm_fill_pose
  rm_go --> rm_fill_pose
  rm_start -.-> t_init
  t_init -.-> x_amcl
  rm_go -.-> t_goal
  t_goal -.-> x_nav2
  x_nav2 -.->|"distance left"| rm_go_feedback
  x_nav2 -.->|"ARRIVED or FAILED"| rm_go
  t_tf -.-> x_nav2
  x_cam -.-> mn_open_camera
  mn_main --> mn_open_camera
  mn_main --> pc_FloorSegmenter_init
  mn_main --> ct_Controller_init
  mn_main --> pl_Planner_init
  mn_main --> mn_StuckDetector_init
  mn_main --> mn_DarkDetector_init
  mn_main --> es_Esp32Client_init
  mn_main -->|"1 picture"| pc_FloorSegmenter_segment
  mn_main -->|"2 floor mask"| pl_Planner_plan
  mn_main -->|"3 checks"| mn_DarkDetector_update
  mn_main -->|"3 checks"| mn_StuckDetector_update
  mn_main -->|"4 plan"| ct_Controller_command
  mn_main --> pc_FloorSegmenter_set_turning
  mn_main --> pl_Planner_reset_target
  mn_main -->|"5 wheel speeds"| es_Esp32Client_send
  mn_main --> es_Esp32Client_stop
  mn_main --> es_Esp32Client_close
  mn_main -->|"6 show"| mn_draw
  mn_main -->|"6 show"| pc_FloorSegmenter_labeled_view
  mn_main -->|"g key"| ct_Controller_reset
  mn_main -->|"g key"| pc_FloorSegmenter_reset
  mn_main -->|"g key"| pl_Planner_reset
  mn_main -->|"g key"| mn_StuckDetector_reset
  mn_StuckDetector_init --> mn_StuckDetector_reset
  mn_StuckDetector_update --> mn_StuckDetector_reset
  mn_StuckDetector_update --> mn_StuckDetector_small
  mn_draw -.-> x_window
  pl_Planner_init --> pl_Planner_reset
  pl_Planner_plan --> pl_cfg
  pl_Planner_plan --> pl_Planner_blocked_result
  pl_Planner_plan --> pl_Planner_free_distance_m
  pl_Planner_free_distance_m --> pl_cfg
  pl_plan --> pl_Planner_plan
  pl_reset --> pl_Planner_reset
  pl_Planner_plan -.->|"result, if called"| pl_draw_plan
  ct_Controller_init --> ct_Controller_reset
  ct_Controller_command --> ct_Controller_start_scan
  ct_Controller_command --> ct_Controller_end_scan
  ct_Controller_command --> ct_Controller_spin
  ct_Controller_command --> ct_Controller_drive
  ct_Controller_command --> ct_Controller_note_block
  ct_Controller_command --> ct_clip
  ct_Controller_start_scan --> ct_Controller_note_block
  ct_Controller_drive --> ct_clip
  es_Esp32Client_init --> es_find_port
  es_Esp32Client_close --> es_Esp32Client_stop
  es_Esp32Client_send -.->|"USB M left right"| rc_loop
  es_Esp32Client_stop -.->|"USB S"| rc_loop
  dg_main --> mn_open_camera
  dg_main --> pc_FloorSegmenter_init
  dg_main --> pl_Planner_init
  dg_main --> ct_Controller_init
  dg_main --> mn_DarkDetector_init
  dg_main --> pc_FloorSegmenter_segment
  dg_main --> pl_Planner_plan
  dg_main --> ct_Controller_command
  dg_main --> mn_DarkDetector_update
  dg_main --> pc_FloorSegmenter_debug_image
  dg_main -.-> f_png
  x_phone -->|"press button"| wt_js_startHold
  x_phone -->|"release button"| wt_js_stopHold
  x_phone -->|"open page"| wt_handleRoot
  x_phone -->|"move slider"| wt_js_sendSet
  x_phone -->|"move slider"| wt_js_showCode
  x_phone -->|"page loads"| wt_handleGet
  x_phone -->|"SAVE button"| wt_handleSave
  wt_js_startHold --> wt_js_stopHold
  wt_js_startHold -.->|"/cmd"| wt_handleCmd
  wt_js_stopHold -.->|"/cmd k=x"| wt_handleCmd
  wt_js_sendSet -.->|"/set"| wt_handleSet
  wt_handleCmd --> wt_applyKey
  wt_applyKey --> wt_drive
  wt_applyKey --> wt_stopMotors
  wt_handleSet --> wt_valuesJson
  wt_handleGet --> wt_valuesJson
  wt_handleSave -.-> f_flash
  f_flash -.->|"saved values"| wt_setup
  wt_setup --> wt_stopMotors
  wt_setup -->|"then repeats"| wt_loop
  wt_loop -->|"web request"| wt_handleRoot
  wt_loop -->|"web request"| wt_handleCmd
  wt_loop -->|"web request"| wt_handleSet
  wt_loop -->|"web request"| wt_handleGet
  wt_loop -->|"web request"| wt_handleSave
  wt_loop -->|"0.5 s no command"| wt_stopMotors
  wt_drive -.-> x_motors
  wt_stopMotors -.-> x_motors
  class sb_twist_to_wheels,sb_lift,sb_ramp,sb_SerialBridge_init,sb_SerialBridge_open,sb_SerialBridge_write,sb_SerialBridge_close,sb_SerialBridge_hard_stop,sb_SerialBridge_on_cmd,sb_SerialBridge_on_cam,sb_SerialBridge_tick,sb_SerialBridge_shutdown,sb_main func
  class tp_wheels_for,tp_Teleop_init,tp_Teleop_publish,tp_Teleop_tick,tp_Teleop_draw,tp_main func
  class sf_ScanFilter_init,sf_ScanFilter_rear_in_laser,sf_ScanFilter_on_scan,sf_main func
  class cal_yaw_of,cal_Calibrate_init,cal_Calibrate_on_odom,cal_Calibrate_wait,cal_Calibrate_run_test,cal_main func
  class cm_open_camera,cm_CameraThread_init,cm_CameraThread_run,cm_CameraThread_latest,cm_CameraThread_stop,cm_GroundProjector_init,cm_GroundProjector_to_ground,cm_GroundProjector_to_pixel,cm_GroundProjector_row_at_distance,cm_draw_grid,cm_load_calibration,cm_solve_tilt_focal func
  class cc_main func
  class cs_CameraSafety_init,cs_CameraSafety_publish_camera_tf,cs_CameraSafety_floor_contacts,cs_CameraSafety_cloud,cs_CameraSafety_image_msg,cs_CameraSafety_step_once,cs_CameraSafety_lost_view,cs_CameraSafety_show_view,cs_main func
  class rm_load,rm_save,rm_get,rm_current_pose,rm_fill_pose,rm_start,rm_go,rm_go_feedback,rm_main func
  class sm_main func
  class lc_robot_base func
  class mp_generate_launch_description func
  class nv_generate_launch_description func
  class pc_cfg,pc_FloorColorModel_init,pc_FloorColorModel_reset,pc_FloorColorModel_ready,pc_FloorColorModel_dist,pc_FloorColorModel_update,pc_FloorColorModel_match,pc_FloorSegmenter_init,pc_FloorSegmenter_reset,pc_FloorSegmenter_set_turning,pc_FloorSegmenter_alpha,pc_FloorSegmenter_smooth,pc_FloorSegmenter_largest_component,pc_FloorSegmenter_drop_small,pc_FloorSegmenter_update_danger_state,pc_FloorSegmenter_up,pc_FloorSegmenter_class_prob,pc_FloorSegmenter_below_floor_line,pc_FloorSegmenter_color_step,pc_FloorSegmenter_segment,pc_FloorSegmenter_labeled_view,pc_FloorSegmenter_debug_image func
  class mn_StuckDetector_init,mn_StuckDetector_reset,mn_StuckDetector_small,mn_StuckDetector_update,mn_DarkDetector_init,mn_DarkDetector_update,mn_draw,mn_open_camera,mn_main old
  class pl_cfg,pl_Planner_init,pl_Planner_reset,pl_Planner_reset_target,pl_Planner_blocked_result,pl_Planner_free_distance_m,pl_Planner_plan,pl_draw_plan,pl_plan,pl_reset old
  class ct_clip,ct_Controller_init,ct_Controller_reset,ct_Controller_spin,ct_Controller_drive,ct_Controller_note_block,ct_Controller_start_scan,ct_Controller_end_scan,ct_Controller_command old
  class es_find_port,es_Esp32Client_init,es_Esp32Client_send,es_Esp32Client_stop,es_Esp32Client_close old
  class dg_main old
  class rc_stopMotors,rc_toPwm,rc_drive,rc_handleLine,rc_setup,rc_loop ino
  class wt_stopMotors,wt_drive,wt_applyKey,wt_handleCmd,wt_valuesJson,wt_handleSet,wt_handleGet,wt_handleSave,wt_handleRoot,wt_setup,wt_loop,wt_js_showCode,wt_js_sendSet,wt_js_startHold,wt_js_stopHold old
  classDef func fill:#e3f2fd,stroke:#1565c0,color:#000
  classDef old fill:#eeeeee,stroke:#757575,color:#000
  classDef ino fill:#fce4ec,stroke:#ad1457,color:#000
  classDef topic fill:#fff9c4,stroke:#f9a825,color:#000
  classDef hw fill:#ffccbc,stroke:#d84315,color:#000
  classDef ext fill:#e1bee7,stroke:#6a1b9a,color:#000
  classDef file fill:#c8e6c9,stroke:#2e7d32,color:#000
```
