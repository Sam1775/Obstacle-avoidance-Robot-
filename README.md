# Vacuum Bot 🌀

A simulated Roomba-style differential-drive robot in ROS 2 + Gazebo, built to autonomously follow a black line track using its onboard camera. It also carries LiDAR-based obstacle-avoidance logic that can run as an alternative behavior.

> ⚠️ **Working copy is incomplete.** The uploaded project is missing files that its own `CMakeLists.txt` and Git history expect: `package.xml` is empty, and `launch/vacuum.launch.py`, `config/bridge.yaml`, and all three files under `vacuum_bot/` (`line_follower_node.py`, `lidar_scanner_node.py`, `path_planner_node.py`) are absent. As-is, `colcon build` will fail. Everything below reflects the last committed ("Restored python nodes") state of the repo, recovered from the local `.git` history — restore those files (`git checkout HEAD -- .` in the repo) before building. See **Restoring Missing Files** at the bottom.

## How It Works

Two independent behaviors are wired up around a common wheeled base:

**1. Line Following (camera-based, active in the current launch file)**
- `line_follower_node.py` subscribes to the robot's camera image, crops the bottom 30% of the frame (the floor just ahead), and thresholds it in HSV to isolate the black line.
- It computes the line's centroid and steers proportionally: keep the line centered by adjusting `angular.z` based on how far the centroid is from the image's horizontal center.
- If no line is found, it slow-rotates in place to search for the track again.

**2. Obstacle Avoidance (LiDAR-based, standalone pair of nodes)**
- `lidar_scanner_node.py` subscribes to the raw 360° LiDAR scan, splits it into **front / left / right** zones, and publishes each zone's minimum obstacle distance to `/processed_scan`.
- `path_planner_node.py` subscribes to `/processed_scan` and drives forward when the front is clear; when an obstacle is within `0.8 m` (+0.2 m buffer), it locks onto whichever side (left/right) is more open and commits to that turn direction until the front clears again — this prevents left/right flickering at a wall.
- These two nodes are **not currently included** in `vacuum.launch.py` (only the line follower is) — they'd need to be added to `LaunchDescription` to run, or launched manually, if you want obstacle-avoidance instead of/alongside line following.

## Robot Model

The robot (`roomba`, package `vacuum_bot`) is a two-wheel differential-drive base with two ball casters, defined in `urdf/vacuum_bot.urdf.xacro` and including:
- Cylindrical chassis (0.25 m radius, 0.15 m tall)
- Two driven wheels (left/right, continuous joints) + two passive caster balls (front/rear) for stability
- **LiDAR** (`urdf/lidar.xacro`): 180-sample GPU LiDAR, ±180°, 0.15–12 m range, on topic `/model/vacuum_bot/scan`
- **Camera** (`urdf/camera.xacro`): 640×480 front-facing camera with an optical-frame correction joint, on topic `/model/vacuum_bot/image_raw`
- A Gazebo `DiffDrive` plugin (`/model/vacuum_bot/cmd_vel`) and a `JointStatePublisher` plugin publishing wheel joint states

## World

`worlds/my_world.sdf` is a flat ground plane with a **black line track** painted on it (a straight segment plus two 90°-ish curves) — the course the line follower is meant to trace.

## Project Structure (as committed)

```
vacuum_bot/
├── vacuum_bot/
│   ├── __init__.py
│   ├── line_follower_node.py      # Camera → line-centroid steering
│   ├── lidar_scanner_node.py      # LiDAR → 3-zone min-distance publisher
│   └── path_planner_node.py       # Zone distances → obstacle-avoidance steering
├── launch/
│   └── vacuum.launch.py           # Brings up Gazebo, robot, bridge, camera view, line follower
├── config/
│   └── bridge.yaml                # ROS↔Gazebo topic bridge spec (cmd_vel, odom, tf, scan)
├── urdf/
│   ├── vacuum_bot.urdf.xacro      # Main robot description
│   ├── lidar.xacro                # LiDAR sensor + link
│   └── camera.xacro               # Camera sensor + link
├── worlds/
│   └── my_world.sdf               # Ground plane + black line track
├── CMakeLists.txt
└── package.xml
```

## Prerequisites

- ROS 2 (Jazzy or compatible) with `ros_gz_sim`, `ros_gz_bridge`, `robot_state_publisher`, `rqt_image_view`
- Gazebo (`gz` sim) matching your ROS 2 distro's bridge
- Python packages: `opencv-python`, `numpy`, `cv_bridge` (usually available via your ROS 2 desktop install)

```bash
pip install opencv-python numpy
```

## Build

```bash
colcon build --packages-select vacuum_bot
source install/setup.bash
```

## Run

```bash
ros2 launch vacuum_bot vacuum.launch.py
```

This will:
1. Launch Gazebo with `my_world.sdf` (ground + line track)
2. Publish the robot description and spawn `vacuum_bot` at the origin
3. Bridge `cmd_vel`, `odom`, `tf`, `scan`, `image_raw`, and `camera_info` between ROS 2 and Gazebo
4. Open `rqt_image_view` on the robot's camera feed
5. Start `line_follower_node`, so the robot begins tracing the black line
6. Attempt a one-shot `gz model` command 3 s in, intended to make sure the LiDAR link is properly recognized by Gazebo (a workaround for a sensor-linking quirk, not strictly required on every setup)

To run **obstacle avoidance** instead, launch the two extra nodes alongside (or instead of) the line follower:
```bash
ros2 run vacuum_bot lidar_scanner_node.py
ros2 run vacuum_bot path_planner_node.py
```

## Key Topics

| Topic | Type | Description |
|---|---|---|
| `/model/vacuum_bot/cmd_vel` | `geometry_msgs/Twist` | Velocity commands (from either behavior) |
| `/model/vacuum_bot/odom` | `nav_msgs/Odometry` | Robot odometry |
| `/model/vacuum_bot/scan` | `sensor_msgs/LaserScan` | LiDAR scan |
| `/model/vacuum_bot/image_raw` | `sensor_msgs/Image` | Camera feed |
| `/model/vacuum_bot/camera_info` | `sensor_msgs/CameraInfo` | Camera calibration |
| `/processed_scan` | `std_msgs/Float32MultiArray` | `[front, left, right]` min distances, from `lidar_scanner_node` |

## Restoring Missing Files

Your local repo's Git history (last commit: `da2126f "Restored python nodes"`) still has everything described above, even though the working directory doesn't. To restore it:

```bash
cd vacuum_bot
git status               # confirms the deleted/modified files listed above
git checkout HEAD -- .    # restores package.xml, launch/, config/, and vacuum_bot/*.py from the last commit
```

Review the diff first if you made intentional edits to `worlds/my_world.sdf` you want to keep — that file also differs from `HEAD` (174 line changes), so a blanket `checkout HEAD -- .` will overwrite it too.

## Notes / Known Limitations

- Line detection uses a fixed HSV brightness threshold (`upper_black = [180,255,80]`) — tune this if the track isn't reliably detected under different lighting.
- The two "modes" (line following vs. obstacle avoidance) both publish to the same `cmd_vel` topic and aren't currently arbitrated — don't run both at once, or their commands will fight each other.
- `path_planner_node`'s direction lock only resets once the front is fully clear again, so tight/narrow obstacle gaps can cause it to commit to a suboptimal side.
