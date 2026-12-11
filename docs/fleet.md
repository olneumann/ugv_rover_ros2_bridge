# Fleet: one map, three rovers

This page is the connection layout for four UGV Rovers on one LAN. One rover carries a lidar and builds the map. Three rovers localize inside that map and drive to arbitrary goals without entering each other's footprint.

This repository ships the bridge on each Pi. The lidar driver, SLAM, and the fleet planner are separate nodes. They use the topics below.

## Why the names change

The default bridge publishes `/cmd_vel`, `/odom`, and TF `odom` to `base_link`, and it serves `/ugv_bridge/stop`. Four Pis with `ROS_DOMAIN_ID` 0 would share those names and fight over one command and one pose.

Each robot gets its own topic parameters and its own frame names. Launch the node in a namespace so the services become `/mapper/ugv_bridge/stop`, `/rover_a/ugv_bridge/stop`, and the same for `rover_b` and `rover_c`.

Every Pi still uses host networking, ROS 2 Jazzy, and the same `ROS_DOMAIN_ID`. `ROS_LOCALHOST_ONLY` stays 0.

```mermaid
flowchart TB
  subgraph lan [LAN, one ROS_DOMAIN_ID]
    fleet[Fleet computer]
    subgraph mapperPi [Mapper Pi, lidar]
      mapBridge[bridge namespace mapper]
      lidar[lidar driver]
      slam[SLAM]
    end
    subgraph aPi [Rover A Pi]
      aBridge[bridge namespace rover_a]
    end
    subgraph bPi [Rover B Pi]
      bBridge[bridge namespace rover_b]
    end
    subgraph cPi [Rover C Pi]
      cBridge[bridge namespace rover_c]
    end
  end

  lidar --> slam
  mapBridge --> slam
  slam -->|/map| fleet
  mapBridge -->|mapper odom and imu| fleet
  aBridge -->|rover_a odom and imu| fleet
  bBridge -->|rover_b odom and imu| fleet
  cBridge -->|rover_c odom and imu| fleet
  fleet -->|mapper/cmd_vel| mapBridge
  fleet -->|rover_a/cmd_vel| aBridge
  fleet -->|rover_b/cmd_vel| bBridge
  fleet -->|rover_c/cmd_vel| cBridge
```

The UART on each Pi is unchanged. Each bridge still owns only its own ESP32. The fleet computer never opens a serial port.

## Frames

`map` is the one shared frame. Each bridge publishes only its own odometry child frame. The mapper's SLAM publishes `map` to `mapper/odom`. The fleet computer publishes `map` to each of the other three odom frames from that rover's known start pose, then keeps the pose current with that rover's `/odom` and `/imu`.

```mermaid
flowchart TB
  map[map]
  map --> mo[mapper/odom]
  map --> ao[rover_a/odom]
  map --> bo[rover_b/odom]
  map --> co[rover_c/odom]
  mo --> mb[mapper/base_link]
  ao --> ab[rover_a/base_link]
  bo --> bb[rover_b/base_link]
  co --> cb[rover_c/base_link]
```

Wheel odometry drifts. The mapper corrects that drift with the lidar. Rover A, B, and C have no lidar, so their pose in `map` is only as good as the bridge odometry after the start pose. Give each of them a measured start pose in the map before they drive.

## Topics

One copy of the map is shared. Everything that commands or reports a single chassis stays under that robot's prefix. The prefix is the `*_topic` parameters in that robot's `bridge.yaml`, not a second bridge.

| Topic | Type | Who publishes | Who subscribes |
|---|---|---|---|
| `/map` | `nav_msgs/OccupancyGrid` | SLAM on the mapper | fleet planner, and anyone viewing the map |
| `/mapper/scan` | `sensor_msgs/LaserScan` | lidar driver | SLAM |
| `/mapper/odom` | `nav_msgs/Odometry` | mapper bridge | SLAM and the fleet pose of the mapper |
| `/mapper/imu` | `sensor_msgs/Imu` | mapper bridge | SLAM, if it fuses gyro |
| `/mapper/cmd_vel` | `geometry_msgs/Twist` | fleet planner | mapper bridge |
| `/rover_a/odom` | `nav_msgs/Odometry` | rover A bridge | fleet localizer for A |
| `/rover_a/imu` | `sensor_msgs/Imu` | rover A bridge | fleet localizer for A |
| `/rover_a/cmd_vel` | `geometry_msgs/Twist` | fleet planner | rover A bridge |
| `/rover_a/camera/image_raw/compressed` | `sensor_msgs/CompressedImage` | rover A camera container | whoever is viewing rover A |
| `/rover_a/goal` | `geometry_msgs/PoseStamped` | operator or mission, `frame_id` `map` | fleet planner |

`rover_b` and `rover_c` repeat the last four rows with their own prefix. Battery, magnetometer, joint states, and joint goals stay on that robot too (`/rover_a/battery`, `/rover_a/joint_goals`, and so on). The camera picture is the page on that Pi. `publish_image: true` in that rover's `camera.yaml` also publishes the JPEG topic in the table. The image is not an input to the map.

`/mapper/scan` and `/map` are the only topics the lidar adds. The three rovers publish no scan. Each rover that has a camera serves its page on that Pi. With `publish_image: true`, the mapper's image is `/mapper/camera/image_raw/compressed`.

Set each bridge like this, with the matching frames. Rover B and rover C swap the prefix.

```yaml
odom_frame: rover_a/odom
base_frame: rover_a/base_link
cmd_vel_topic: /rover_a/cmd_vel
odom_topic: /rover_a/odom
imu_topic: /rover_a/imu
mag_topic: /rover_a/imu/mag
battery_topic: /rover_a/battery
joint_states_topic: /rover_a/joint_states
joint_goals_topic: /rover_a/joint_goals
```

The camera container reads `src/ugv_rover_camera/config/camera.yaml`. Give that file the same prefix:

```yaml
image_topic: /rover_a/camera/image_raw/compressed
frame_id: rover_a/camera_optical_frame
```

## Building the map

The mapper is the only robot that moves while the map is still empty. Its bridge odometry and the lidar scan feed SLAM. SLAM publishes `/map` and the transform `map` to `mapper/odom`.

```mermaid
sequenceDiagram
  participant Lidar
  participant Bridge
  participant SLAM
  participant Fleet
  Lidar->>SLAM: /mapper/scan
  Bridge->>SLAM: /mapper/odom
  SLAM->>Fleet: /map
  SLAM->>Fleet: TF map to mapper/odom
  Bridge->>Fleet: TF mapper/odom to mapper/base_link
```

When the floor is covered, keep `/map` latched and stop mapping, or leave SLAM running so the mapper can refresh cells it sees. The three other rovers only read `/map`. They do not write it.

## Localizing the three

For each of rover A, B, and C:

1. Place the rover on a known free cell.
2. Publish that pose once as `map` to `rover_a/odom` (and the same for B and C).
3. From then on, compose that transform with the bridge TF `rover_a/odom` to `rover_a/base_link`.

The fleet computer reads `/rover_a/odom` and `/rover_a/imu` so a jump in wheel travel can be rejected the same way the bridge already rejects a jump larger than 0.5 m. The pose used for planning is `rover_a/base_link` in `map`.

The mapper's pose is `mapper/base_link` in `map`, taken from SLAM rather than from a fixed start pose.

## Driving without collisions

Goals are independent. Any rover, including the mapper, may be given any pose in the free space of `/map`. Nothing in this layout assigns a lane or a formation.

Each planning cycle the fleet computer stamps all four footprints into a costmap copied from `/map`. A footprint is the rover body in `map`, grown by a margin so two robots cannot pass through each other. The planner for one rover treats the other three footprints as occupied. It then publishes `Twist` only on that rover's `cmd_vel`.

```mermaid
flowchart TD
  goals[Goal pose in map for this rover]
  poses[Four base_link poses in map]
  grid[/map OccupancyGrid/]
  cost[Costmap with the other three footprints occupied]
  plan[Plan a path for this rover]
  cross{Path enters another footprint?}
  zero[Publish a zero Twist]
  twist[Publish Twist on this rover's cmd_vel]
  bridge[That rover's bridge]
  esp[That rover's ESP32]

  grid --> cost
  poses --> cost
  goals --> plan
  cost --> plan
  plan --> cross
  cross -->|yes| zero
  cross -->|no| twist
  zero --> bridge
  twist --> bridge
  bridge --> esp
```

If two planned paths still cross, the rover whose goal arrived later publishes a zero twist and waits. The other rover keeps its path. A zero twist is still a `cmd_vel`, so the bridge does not apply the 0.5 s timeout and stop on its own. When the planner has no goal and stops publishing, the bridge sends `T:1` and the wheels stop.

The mapper's footprint is one of the four. A rover planning past the mapper treats the mapper as occupied even while the mapper is also driving.

E-stop stays per robot: `/rover_a/ugv_bridge/estop` stops rover A and drops its servo torque. It does not stop the others. A fleet stop calls estop on all four namespaces.
