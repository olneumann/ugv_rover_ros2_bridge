# Connection and topics

One Raspberry Pi owns the ESP32 driver board and the camera. Two Docker containers on that Pi share the host network. The bridge owns the UART. The camera container owns the V4L2 device and publishes JPEG. Other computers on the LAN see the same topics when they run ROS 2 Jazzy with the same `ROS_DOMAIN_ID`.

## Link

The ESP32 is wired to the Pi GPIO UART. Both containers use the host network, so DDS is the Pi's own network. The serial device is mapped into the bridge as `/dev/ugv`. The camera device is mapped into the camera container as `/dev/video0`.

| | |
|---|---|
| Pi 5 device | `/dev/ttyAMA0` |
| Other Pi models | `/dev/serial0` |
| USB serial | `/dev/ttyUSB0`, passed in as `UGV_SERIAL_PORT` |
| Inside the bridge container | `/dev/ugv` |
| Camera on the Pi | `/dev/video0`, or `UGV_CAMERA_DEVICE` |
| Inside the camera container | `/dev/video0` |
| Framing | 115200 8N1, one JSON object, ended by `\n` |
| ROS 2 | Jazzy, `network_mode: host`, `ROS_DOMAIN_ID` default 0 |
| Discovery | `ROS_LOCALHOST_ONLY` default 0, so the graph is visible on the LAN |

One process can own the UART. The bridge and the Waveshare `ugv_rpi/app.py` cannot both open it. Bring-up sends `{"T":300,"mode":0,"mac":"00:00:00:00:00:00"}`, so ESP-NOW broadcast does not drive the wheels. The UART is the drive input.

```mermaid
flowchart LR
  pc[Other computer<br/>ROS 2 Jazzy]
  subgraph pi [Raspberry Pi]
    bridge[ugv_rover_bridge]
    camera[ugv_rover_camera]
  end
  esp[ESP32 firmware]
  lens[V4L2 camera]

  pc <-->|DDS, ROS_DOMAIN_ID| bridge
  pc -->|browser on the access point| camera
  camera --> lens
  bridge <-->|UART /dev/ugv<br/>JSON line 115200| esp
```

After the port opens, the node writes these lines once. `T:900` is stored in the ESP boot mission.

```mermaid
sequenceDiagram
  participant Bridge
  participant ESP
  Bridge->>ESP: T:900 main and module
  Bridge->>ESP: T:131 stream on
  Bridge->>ESP: T:142 period 50 ms
  Bridge->>ESP: T:143 echo off
  Bridge->>ESP: T:300 ESP-NOW drive off
  Bridge->>ESP: T:1 wheels stopped
  loop about every 50 ms
    ESP->>Bridge: T:1001 telemetry
  end
```

## Topics on one robot

Names below are the defaults in `src/ugv_rover_bridge/config/bridge.yaml`. The image topic is the default in `src/ugv_rover_camera/config/camera.yaml`. Each name is a parameter, so a second robot can use a prefix. See [Fleet](fleet.md).

The bridge also publishes TF `odom` to `base_link` from the same pose as `/odom`.

```mermaid
flowchart TB
  subgraph host [ROS 2 graph]
    cmd["/cmd_vel Twist"]
    goals["/joint_goals JointState"]
    odom["/odom Odometry"]
    imu["/imu Imu"]
    mag["/imu/mag MagneticField"]
    bat["/battery BatteryState"]
    joints["/joint_states JointState"]
    image["http://rover:8080/"]
  end
  bridge[ugv_bridge]
  camnode[ugv_camera]
  esp[ESP32]
  lens[V4L2 camera]

  cmd --> bridge
  goals --> bridge
  bridge --> odom
  bridge --> imu
  bridge --> mag
  bridge --> bat
  bridge --> joints
  bridge -->|T:13 T:132 T:133 T:506 T:507| esp
  esp -->|T:1001 T:505| bridge
  lens --> camnode
  camnode --> image
```

| Topic | Type | Direction | On the wire |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | into the bridge | `T:13`. `linear.x` is forward m/s, `angular.z` is yaw rad/s, positive counterclockwise from above |
| `/odom` | `nav_msgs/Odometry` | out | `odl`, `odr`, `L`, `R` in `T:1001`. Wheel travel is integrated on the Pi |
| `/imu` | `sensor_msgs/Imu` | out | raw ICM-20948 counts in `T:1001`, scaled in the node. Orientation is left unknown |
| `/imu/mag` | `sensor_msgs/MagneticField` | out | `mx`, `my`, `mz` |
| `/battery` | `sensor_msgs/BatteryState` | out | `v` centivolts, so 1197 is 11.97 V |
| `/joint_states` | `sensor_msgs/JointState` | out | `camera_pan` and `camera_tilt` from `T:1001` when `module` is 2. SO-101 joints from `T:505` |
| `/joint_goals` | `sensor_msgs/JointState` | into the bridge | camera as `T:133`, SO-101 as `T:507` or `T:506`. One message may name both |
| `/lights` | `std_msgs/UInt8` | into the bridge | `T:132` IO4, rover bottom lights, PWM 0..255. IO5 stays as it was |
| `/camera_light` | `std_msgs/UInt8` | into the bridge | `T:132` IO5, camera light, PWM 0..255. IO4 stays as it was |
| `/so101_torque` | `std_msgs/Bool` | into the bridge | `T:508` cmd 1 or 0 for IDs 1..6. false also drops later SO-101 goals |
| `/gimbal_torque` | `std_msgs/Bool` | into the bridge | `T:508` for IDs 7 and 8. false also drops later pan-tilt goals |
| `/camera/image_raw/compressed` | `sensor_msgs/CompressedImage` | out of the camera container, only when `publish_image` is true | JPEG from the Pi V4L2 device. `frame_id` is `camera_optical_frame`. Pan and tilt stay on `/joint_states` |

The camera page is `http://<rover-ip>:8080/` on the access point. The picture is the left panel. The right panel is the tracking modes, plus Start and Stop. Start creates `ugv_rover_autonomy` on this rover's Docker and leaves it on the host network, so `/cmd_vel`, `/lights`, and `/camera_light` reach the bridge here. The image is built by `scripts/up.sh` from the sibling `ugv_rover_autonomy` checkout and is not started at boot. Stop sends SIGTERM, and the node publishes a zero twist. Person follow holds about 1 m. One person is kept for 12 s when several are visible. A person whose box grows faster than 1.2 m/s makes the rover turn around and flash both lights. Boxes come back on `/track/boxes` and are drawn on the page. The JPEG on `/camera/image_raw/compressed` stays the camera, without those boxes. The default request is 640×480 at 10 Hz, from `src/ugv_rover_camera/config/camera.yaml`. The bytes are the camera's MJPEG and stay on this Pi. `publish_image: true` also puts that JPEG on the topic above, reliable, keep-last 1. `scripts/up.sh` starts that container from `ros:jazzy-ros-base` when the capture device exists. `UGV_CAMERA_ENABLE=false` leaves it stopped. The raw `sensor_msgs/Image` is unpublished.

`/cmd_vel` has to keep arriving faster than `cmd_vel_timeout` (0.5 s). A quiet publisher lets the bridge roll until that timeout, then it sends `T:1` zeros. `T:13` does not refresh the firmware watchdog, so the bridge also repeats the last twist about every 0.2 s while the command is fresh.

A twist that would push either wheel past `wheel_limit_mps` (2 m/s) is scaled down. The curvature stays.

SO-101 positions are URDF radians, `sign * (steps - 2047) * 2π / 4096 + offset`. Pan and tilt are radians of the `T:133` degrees, and 0 is centre. Pan stays inside ±180 degrees. Tilt stays inside −30..90 degrees.

Joint names: `shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`, `wrist_roll`, `gripper`, `camera_pan`, `camera_tilt`.

## Services

The node name is `ugv_bridge`. On a single robot the services are global.

| Service | Type | Effect |
|---|---|---|
| `/ugv_bridge/stop` | `std_srvs/Trigger` | `T:1` zeros. Wheels stop, servo torque stays |
| `/ugv_bridge/estop` | `std_srvs/Trigger` | `T:0`. Wheels zero and torque drops on every servo, including the arm and the camera |
| `/ugv_bridge/clear_estop` | `std_srvs/Trigger` | `/cmd_vel` is accepted again. The next SO-101 `/joint_goals` sends `T:508` cmd 1 so that arm holds again. Camera torque stays off |

A normal container stop writes `T:1` zeros. `release_servos_on_shutdown: true` writes `T:0` instead.
