# ugv_rover_ros2_bridge

This folder runs on the Raspberry Pi that has the ESP32 driver board on its GPIO UART. Two Docker containers share the host network and one `ROS_DOMAIN_ID`.

The bridge container opens that port and is the ROS 2 node for the `ugv_rover_esp_firmware`. The firmware speaks one JSON object per line at 115200 8N1. The container publishes odometry, IMU, magnetometer, battery, and joint state from that stream, and it turns `/cmd_vel` into `{"T":13,"X":...,"Z":...}`.

The camera container opens the Pi V4L2 device and publishes that camera's MJPEG on `/camera/image_raw/compressed`. It uses the `ros:jazzy-ros-base` image already on the Pi, with this package mounted in, and does not install OpenCV. The UART stays with the bridge. `scripts/up.sh` starts the camera container when `/dev/video0` exists, or when `UGV_CAMERA_DEVICE` names another capture node.

## On the Pi, once

SSH to the Pi, clone this repo, and run the setup script as the normal login user:

```bash
git clone https://rmc-github.robotic.dlr.de/neum-oi/ugv_rover_ros2_bridge.git
cd ugv_rover_ros2_bridge
bash scripts/prepare-pi.sh
```

That script installs Docker if it is missing, puts your user in the `docker` group, turns the serial login shell off, turns the UART hardware on, and removes the Waveshare `ugv_rpi/app.py` line from your crontab. `app.py` opens the same UART and is started again at boot, so the bridge cannot share the port with it. It enables `ugv-rover-bridge.service`, so the next reboot starts the bridge and the camera container and leaves the bridge waiting for the host. It also adds a `ros2` function to `~/.bashrc` that runs the ROS 2 CLI inside the bridge container. After a new shell, `ros2 topic list` is the same as `bash scripts/ros2.sh topic list`. The container has to be up.

Log out and back in, then reboot:

```bash
sudo reboot
```

After reboot, the ESP should be on `/dev/ttyAMA0` (Pi 5) or `/dev/serial0` (other Pi models). The bridge service starts on its own and waits for `/cmd_vel` and `/joint_goals`.

## Join the teleop access point

The operator Pi in `ugv_rover_teleop` hosts a Wi-Fi network with `bash scripts/rover-ap.sh up`. This rover joins it. Copy the SSID and password into `config/rover-ap.env` so they match that repo, then:

```bash
bash scripts/join-ap.sh up
```

The profile reconnects at boot. `bash scripts/join-ap.sh status` shows the address. `bash scripts/join-ap.sh down` disconnects. The bridge container uses the host network, so it sees this address. `scripts/up.sh` reads `ROS_DOMAIN_ID` from the same file unless you already exported one.

For a USB serial adapter instead of the GPIO UART, start the bridge with that device:

```bash
export UGV_SERIAL_PORT=/dev/ttyUSB0
bash scripts/up.sh
```

## On the Pi after a reboot

`prepare-pi.sh` enables `ugv-rover-bridge.service`. A reboot runs `scripts/up.sh`, waits until the access-point client has an address, and starts the bridge. When a V4L2 camera is present it starts the camera container too. The bridge node then waits for `/cmd_vel` and `/joint_goals`. `join-ap.sh` already saves that Wi-Fi connection, so it comes back on its own. When the connection comes up later, NetworkManager restarts the bridge so DDS uses the new address.

On a machine that already ran `prepare-pi.sh` before this service existed:

```bash
bash scripts/install-boot.sh
```

The first start downloads the ROS 2 Jazzy image and builds `ugv_rover_bridge`. That needs a network connection and several minutes. Later boots reuse the image. The camera container uses that same ROS base and the camera package from this repo. It does not install OpenCV.

To rebuild, or to start the bridge without rebooting:

```bash
cd ~/ugv_rover_ros2_bridge
bash scripts/up.sh
```

`up.sh` stops a running `ugv_rpi/app.py`, maps the UART into the bridge container as `/dev/ugv`, and starts the bridge in the background. A camera device is mapped into the camera container as `/dev/video0`. Docker restarts a container if its process exits. `bash scripts/down.sh` stops both until the next reboot. `sudo systemctl disable --now ugv-rover-bridge` leaves them stopped across reboots.

Watch the log until it prints `ESP stream up` and a battery voltage:

```bash
bash scripts/logs.sh
```

## Talk to the robot

Keyboard driving and a SO-101 teacher arm are `ugv_rover_teleop`. It publishes this `/cmd_vel` and `/joint_goals`, and the bridge copies them onto the rover.

These commands run the ROS 2 tools inside the container. After `prepare-pi.sh` and a new shell, `ros2` is the same CLI, so `ros2 topic list` works on its own. Publish `cmd_vel` faster than `cmd_vel_timeout` (0.5 s in the config). A publisher that sends one message and goes quiet lets the bridge roll for that timeout, then it sends a closed-loop stop.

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

Move the pan-tilt and the SO-101 on `/joint_goals`. One message is enough. Positions are radians.

Pan and tilt use 0 as centre. Pan stays inside ±π and tilt inside about −0.52..1.57 (−30°..90°). A goal that names only one of them keeps the other where it last was. This pans about 30° and tilts about 20° up, then returns to centre:

```bash
bash scripts/ros2.sh topic pub --once /joint_goals sensor_msgs/msg/JointState \
  "{name: ['camera_pan', 'camera_tilt'], position: [0.52, 0.35]}"
bash scripts/ros2.sh topic pub --once /joint_goals sensor_msgs/msg/JointState \
  "{name: ['camera_pan', 'camera_tilt'], position: [0.0, 0.0]}"
```

SO-101 positions are URDF joint radians, the same frame as the SO-101 driver. Zero is encoder step 2047, then the sign and offset in the config. Naming `shoulder_pan` and each following joint, in that order, moves them together. Naming one joint moves only that servo. This holds the calibrated pose, then moves the shoulder by 0.4 rad:

```bash
bash scripts/ros2.sh topic pub --once /joint_goals sensor_msgs/msg/JointState \
  "{name: ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper'], position: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}"
bash scripts/ros2.sh topic pub --once /joint_goals sensor_msgs/msg/JointState \
  "{name: ['shoulder_pan'], position: [0.4]}"
```

One message can name the camera and the arm. The bridge sends `T:133` for pan-tilt and `T:507` or `T:506` for the arm. A position command does not turn torque on. The first SO-101 goal sends `{"T":508,"cmd":1}` for IDs 1..6. The first camera goal sends `{"T":508,"id":7,"cmd":1}` and `{"T":508,"id":8,"cmd":1}`. `/so101_torque` and `/gimbal_torque` (`std_msgs/Bool`) hold or release those groups. False also drops later goals for that group, so a teacher or a stick cannot turn the servos back on. Every camera goal also sends `{"T":137,"s":0,"y":0}` so steady mode stops rewriting pan to 0.

```bash
bash scripts/ros2.sh topic pub --once /joint_goals sensor_msgs/msg/JointState \
  "{name: ['camera_pan', 'camera_tilt', 'shoulder_pan'], position: [0.52, 0.35, 0.4]}"
```

`/joint_states` carries pan and tilt when `module` is 2, and the arm while `servo_poll_period` is above 0. The default config turns both on.

```bash
bash scripts/ros2.sh topic echo /joint_states
```

The camera container serves the picture on this Pi at `http://<rover-ip>:8080/`. Join the rover access point and open that page. OpenCV reads the camera and paints an overlay on it, the same way `ugv_rpi` `cv_ctrl` does, so face and object boxes can be drawn there later. `scripts/up.sh` prints the URL from the access-point address. The camera opens at 640×480, 30 Hz, JPEG quality 40. A slow viewer, or a radio at about −75 dBm or worse, steps that down: 15, 10, then 5 Hz, then quality 25 and 15, then 480×360 and 320×240. A quick link steps back up. The camera log prints the page URL once a frame arrives, and again when the step changes. `publish_image: true` in `src/ugv_rover_camera/config/camera.yaml` also publishes `/camera/image_raw/compressed` (`sensor_msgs/CompressedImage`, `format` `jpeg`, `frame_id` `camera_optical_frame`), which the teleop computer serves on the building Wi-Fi. `bash scripts/logs.sh` follows the bridge and, when that container is running, the camera.

```bash
UGV_CAMERA_DEVICE=/dev/video0 bash scripts/up.sh
UGV_CAMERA_ENABLE=false bash scripts/up.sh
```

`UGV_CAMERA_ENABLE=false` starts the bridge with no image topic. With the camera container already running, a change to `src/ugv_rover_camera/config/camera.yaml` applies on restart:

```bash
docker compose --profile camera restart camera
```

The rover bottom lights are ESP IO4 and the camera light is ESP IO5. Each is PWM 0 off through 255 full. The bridge sends `{"T":132,"IO4":255,"IO5":0}` when only the bottom lights are on. A message on one topic leaves the other channel as it was.

```bash
bash scripts/ros2.sh topic pub --once /lights std_msgs/msg/UInt8 "{data: 255}"
bash scripts/ros2.sh topic pub --once /camera_light std_msgs/msg/UInt8 "{data: 255}"
bash scripts/ros2.sh topic pub --once /lights std_msgs/msg/UInt8 "{data: 0}"
bash scripts/ros2.sh topic pub --once /camera_light std_msgs/msg/UInt8 "{data: 0}"
```

E-stop zeros the wheels and releases torque on every servo, including the arm and the camera:

```bash
bash scripts/ros2.sh service call /ugv_bridge/estop std_srvs/srv/Trigger {}
bash scripts/ros2.sh service call /ugv_bridge/clear_estop std_srvs/srv/Trigger {}
```

`clear_estop` allows `/cmd_vel` again. The next `/joint_goals` that names an SO-101 joint sends `{"T":508,"cmd":1}` so that arm holds again, unless `/so101_torque` is false. The next goal that names the camera turns torque back on for the pan and tilt servos, unless `/gimbal_torque` is false.

Another computer on the same LAN sees these topics when it uses ROS 2 Jazzy and the same `ROS_DOMAIN_ID` (default 0). Set a different id before `up.sh` with `export ROS_DOMAIN_ID=7`.

## Stop

```bash
bash scripts/down.sh
```

That stops the bridge until the next reboot, which starts it again. On a normal stop the node writes `{"T":1,"L":0,"R":0}` so the wheels stop and the servos keep torque. Set `release_servos_on_shutdown: true` in the config if a stop should also drop every servo.

## What crosses the UART

Bring-up, once, after the port opens:

| Line | Why |
|---|---|
| `{"T":900,"main":2,"module":2}` | UGV Rover geometry, pan-tilt feedback on. Stored on the ESP, so it survives reboot. The SO-101 stays on the same bus |
| `{"T":131,"cmd":1}` | `T:1001` stream on |
| `{"T":142,"cmd":50}` | 50 ms between stream lines |
| `{"T":143,"cmd":0}` | Command echo off |
| `{"T":300,"mode":0,"mac":"00:00:00:00:00:00"}` | ESP-NOW broadcast does not drive this base |
| `{"T":1,"L":0,"R":0}` | Closed-loop stop, and it arms the firmware watchdog |

The bridge also sends the Pi's IPv4 as `{"T":32,"ip":"192.168.1.42","iface":"wlan0"}`. The OLED then alternates every 5 seconds between the ESP Wi-Fi address and that Pi address. The line repeats every 30 seconds, and again when the address changes, so an ESP reboot picks it up. An empty `ip` clears the Pi page. The address is the default-route interface, otherwise `wlan0`, `eth0`, or `end0`.

`main` in `src/ugv_rover_bridge/config/bridge.yaml` must match the chassis: `1` RaspRover (track 0.125 m), `2` UGV Rover (0.172 m), `3` UGV Beast (0.141 m). The same track is used to integrate `odl` and `odr`.

`/cmd_vel` `linear.x` is forward m/s and `angular.z` is yaw rad/s, positive counterclockwise from above. A twist that would push either wheel past 2 m/s is scaled down so the curvature stays. If `/cmd_vel` goes quiet, the bridge sends `T:1` zeros. `T:13` alone does not refresh the firmware watchdog, and the last twist would otherwise stay latched.

| ROS 2 | Direction | On the wire |
|---|---|---|
| `/cmd_vel` `geometry_msgs/Twist` | Pi to ESP | `T:13` |
| `/odom` `nav_msgs/Odometry` and TF `odom` to `base_link` | ESP to Pi | `odl`, `odr`, `L`, `R` in `T:1001` |
| `/imu` `sensor_msgs/Imu` | ESP to Pi | raw ICM-20948 counts, scaled in the node. Orientation is left unknown |
| `/imu/mag` `sensor_msgs/MagneticField` | ESP to Pi | `mx`, `my`, `mz` |
| `/battery` `sensor_msgs/BatteryState` | ESP to Pi | `v` centivolts, so 1197 is 11.97 V |
| `/joint_states` | ESP to Pi | `camera_pan` and `camera_tilt` from `T:1001` when `module` is 2, SO-101 from `T:505`, RoArm joints when `module` is 1 |
| `/joint_goals` `sensor_msgs/JointState` | Pi to ESP | SO-101 ticks as `T:507` or `T:506`, camera as `T:133`, RoArm as `T:102` or `T:101`. One message may name the camera and the arm |
| `/lights` `std_msgs/UInt8` | Pi to ESP | `T:132` IO4, the rover bottom lights. PWM 0..255. IO5 stays as it was |
| `/camera_light` `std_msgs/UInt8` | Pi to ESP | `T:132` IO5, the camera light. PWM 0..255. IO4 stays as it was |

Pan and tilt angles stay in `/joint_states`. The picture is the page on this Pi, `http://<rover-ip>:8080/`, JPEG off the Pi V4L2 device. `publish_image: true` also publishes `/camera/image_raw/compressed` with `frame_id` `camera_optical_frame`. That node publishes no transform. A URDF that uses `camera_pan` and `camera_tilt` from `/joint_states` can attach the optical frame to the gimbal.

IMU axes are the raw chip axes in `base_link`. With `module: 1` the firmware replaces `ax`, `ay`, and `az` with the arm position, so the bridge marks linear acceleration unknown.

SO-101 joint positions are URDF radians: `sign * (steps - 2047) * 2π / 4096 + offset`, the same conversion as the SO-101 driver. The bridge writes encoder ticks on `T:506` and `T:507`, not raw servo degrees. Signs and offsets live in `so101_signs` and `so101_offsets_rad`. `camera_pan` and `camera_tilt` stay in the pan-tilt frame: radians of the `T:133` degrees, with 0 at centre. Pan is limited to ±180 degrees and tilt to −30..90 degrees. Those two frames are independent, so both can move in one goal.

Joint names: `shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`, `wrist_roll`, `gripper`, `camera_pan`, `camera_tilt`, `roarm_base`, `roarm_shoulder`, `roarm_elbow`, `roarm_hand`.

Arm feedback is a `T:505` read of IDs 1..6 every `servo_poll_period`. Pan and tilt for `module: 2` ride inside `T:1001`. A `T:505` reply for the camera servos is ignored, because those degrees are the raw servo angle rather than the pan-tilt angle.

## Change the config

Edit `src/ugv_rover_bridge/config/bridge.yaml`. The running bridge reads that file directly. The camera reads `src/ugv_rover_camera/config/camera.yaml` the same way.

```bash
docker compose restart bridge
docker compose --profile camera restart camera
```

A change to a Python package or a Dockerfile needs a rebuild:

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
