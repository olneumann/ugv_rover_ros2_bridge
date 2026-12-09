# UGV Rover ROS 2 bridge

This folder runs on the Raspberry Pi that has the ESP32 driver board on its GPIO UART. One Docker container opens that port and is the ROS 2 node for the `ugv_rover_ros_platformio` firmware. The firmware speaks one JSON object per line at 115200 8N1.

The container publishes odometry, IMU, magnetometer, and battery from the `T:1001` stream, and it turns `/cmd_vel` into `{"T":13,"X":...,"Z":...}`.

## On the Pi, once

SSH to the Pi, clone this repo, and run the setup script as the normal login user:

```bash
git clone https://rmc-github.robotic.dlr.de/neum-oi/ugv_rover_ros2.git
cd ugv_rover_ros2
bash scripts/prepare-pi.sh
```

That script installs Docker if it is missing, puts your user in the `docker` group, turns the serial login shell off, turns the UART hardware on, and removes the Waveshare `ugv_rpi/app.py` line from your crontab. `app.py` opens the same UART and is started again at boot, so the bridge cannot share the port with it.

Log out and back in, then reboot:

```bash
sudo reboot
```

After reboot, the ESP should be on `/dev/ttyAMA0` (Pi 5) or `/dev/serial0` (other Pi models). For a USB serial adapter, start with that device:

```bash
export UGV_SERIAL_PORT=/dev/ttyUSB0
bash scripts/up.sh
```

## On the Pi, every time you want the bridge

```bash
cd ~/ugv_rover_ros2
bash scripts/up.sh
```

The first run downloads the ROS 2 Jazzy image and builds `ugv_rover_bridge`. That needs a network connection and several minutes. Later runs reuse the image.

`up.sh` stops a running `ugv_rpi/app.py`, maps the UART into the container as `/dev/ugv`, and starts the bridge in the background. The container restarts on its own until you run `down.sh`.

Watch the log until it prints `ESP stream up` and a battery voltage:

```bash
bash scripts/logs.sh
```

## Talk to the robot

These commands run the ROS 2 tools inside the container. Publish `cmd_vel` faster than `cmd_vel_timeout` (0.5 s in the config). A publisher that sends one message and goes quiet lets the bridge roll for that timeout, then it sends a closed-loop stop.

```bash
bash scripts/ros2.sh topic list
bash scripts/ros2.sh topic echo /battery --once
bash scripts/ros2.sh topic echo /odom
```

Drive forward at 0.1 m/s for about two seconds, then stop:

```bash
bash scripts/ros2.sh topic pub --rate 10 --times 20 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.1}, angular: {z: 0.0}}"
bash scripts/ros2.sh service call /ugv_bridge/stop std_srvs/srv/Trigger {}
```

E-stop zeros the wheels and releases torque on every servo, including the arm and the camera:

```bash
bash scripts/ros2.sh service call /ugv_bridge/estop std_srvs/srv/Trigger {}
bash scripts/ros2.sh service call /ugv_bridge/clear_estop std_srvs/srv/Trigger {}
```

`clear_estop` allows `/cmd_vel` again. Servo torque stays off until the ESP receives a torque command.

Another computer on the same LAN sees these topics when it uses ROS 2 Jazzy and the same `ROS_DOMAIN_ID` (default 0). Set a different id before `up.sh` with `export ROS_DOMAIN_ID=7`.

## Stop

```bash
bash scripts/down.sh
```

On a normal stop the node writes `{"T":1,"L":0,"R":0}` so the wheels stop and the servos keep torque. Set `release_servos_on_shutdown: true` in the config if a stop should also drop every servo.

## What crosses the UART

Bring-up, once, after the port opens:

| Line | Why |
|---|---|
| `{"T":900,"main":2,"module":0}` | UGV Rover geometry. Stored on the ESP, so it survives reboot |
| `{"T":131,"cmd":1}` | `T:1001` stream on |
| `{"T":142,"cmd":50}` | 50 ms between stream lines |
| `{"T":143,"cmd":0}` | Command echo off |
| `{"T":300,"mode":0,"mac":"00:00:00:00:00:00"}` | ESP-NOW broadcast does not drive this base |
| `{"T":1,"L":0,"R":0}` | Closed-loop stop, and it arms the firmware watchdog |

`main` in `src/ugv_rover_bridge/config/bridge.yaml` must match the chassis: `1` RaspRover (track 0.125 m), `2` UGV Rover (0.172 m), `3` UGV Beast (0.141 m). The same track is used to integrate `odl` and `odr`.

`/cmd_vel` `linear.x` is forward m/s and `angular.z` is yaw rad/s, positive counterclockwise from above. A twist that would push either wheel past 2 m/s is scaled down so the curvature stays. If `/cmd_vel` goes quiet, the bridge sends `T:1` zeros. `T:13` alone does not refresh the firmware watchdog, and the last twist would otherwise stay latched.

| ROS 2 | Direction | On the wire |
|---|---|---|
| `/cmd_vel` `geometry_msgs/Twist` | Pi to ESP | `T:13` |
| `/odom` `nav_msgs/Odometry` and TF `odom` to `base_link` | ESP to Pi | `odl`, `odr`, `L`, `R` in `T:1001` |
| `/imu` `sensor_msgs/Imu` | ESP to Pi | raw ICM-20948 counts, scaled in the node. Orientation is left unknown |
| `/imu/mag` `sensor_msgs/MagneticField` | ESP to Pi | `mx`, `my`, `mz` |
| `/battery` `sensor_msgs/BatteryState` | ESP to Pi | `v` centivolts, so 1197 is 11.97 V |
| `/joint_states` | ESP to Pi | `pan` and `tilt` when `module` is 2, RoArm joints when `module` is 1 |
| `/joint_goals` `sensor_msgs/JointState` | Pi to ESP | SO-101 as `T:507` or `T:506`, camera as `T:133`, RoArm as `T:102` or `T:101` |

IMU axes are the raw chip axes in `base_link`. With `module: 1` the firmware replaces `ax`, `ay`, and `az` with the arm position, so the bridge marks linear acceleration unknown.

SO-101 joint positions are radians of the servo angle. The middle of travel is pi radians (180 degrees on the wire), which is what `T:507` calls centre. `camera_pan` and `camera_tilt` are radians of the `T:133` degrees, and 0 is centre. Pan is limited to ±180 degrees and tilt to −30..90 degrees.

Joint names: `shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`, `wrist_roll`, `gripper`, `camera_pan`, `camera_tilt`, `roarm_base`, `roarm_shoulder`, `roarm_elbow`, `roarm_hand`.

Servo feedback for the arm is off until you set `servo_poll_period` above 0. That sends `T:505` on that period. Pan and tilt for `module: 2` already ride inside `T:1001`.

## Change the config

Edit `src/ugv_rover_bridge/config/bridge.yaml`. The running container reads that file directly.

```bash
docker compose restart bridge
```

A change to the Python package or the Dockerfile needs a rebuild:

```bash
bash scripts/up.sh
```

## If the port is busy

Only one process can own the UART.

```bash
pgrep -af 'ugv_rpi/app.py'
crontab -l
```

`prepare-pi.sh` removes the reboot job. If `app.py` is back, stop it and run `bash scripts/up.sh` again. A serial console still on the header UART looks like a second owner; the prepare script turns that console off, and a reboot is what makes it stick.
