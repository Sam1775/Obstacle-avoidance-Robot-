# Vacuum Bot — Obstacle Avoidance 🚧

LiDAR-based obstacle avoidance for the `vacuum_bot` differential-drive robot in ROS 2 + Gazebo. Two nodes work together: one turns raw LiDAR data into simple zone distances, the other turns those distances into steering commands that dodge obstacles and keep the robot moving.

> ⚠️ **Working copy is incomplete.** `lidar_scanner_node.py` and `path_planner_node.py` are missing from the uploaded project (along with `package.xml`, the launch file, and `config/bridge.yaml`), though they exist in the repo's Git history. Restore them with `git checkout HEAD -- .` in the project root before building — see the note at the bottom.

## How It Works

**1. `lidar_scanner_node.py` — LiDAR → Zone Distances**
- Subscribes to the raw 360° scan on `/model/vacuum_bot/scan`.
- Splits the scan array into three equal zones: **right** (start of array), **front** (middle), **left** (end of array).
- For each zone, finds the minimum valid distance (ignoring `inf` readings and anything closer than 0.15 m).
- Publishes `[front, left, right]` as a `Float32MultiArray` on `/processed_scan`.

**2. `path_planner_node.py` — Zone Distances → Steering**
- Subscribes to `/processed_scan`.
- **Clear path** (front > 1.0 m, i.e. safe distance + 0.2 m buffer): drives straight ahead at `linear.x = 0.3`, and resets its turning memory.
- **Obstacle ahead** (front ≤ 1.0 m): slows to a crawl (`linear.x = 0.05`) and turns toward whichever side is more open (left vs. right). Crucially, it **locks in** that turn direction and keeps turning that way until the front is clear again — this stops the robot from flickering back and forth between left and right when it's boxed in.
- Publishes the resulting `Twist` to `/model/vacuum_bot/cmd_vel`.

```
LiDAR scan ──▶ lidar_scanner_node ──▶ /processed_scan ──▶ path_planner_node ──▶ cmd_vel
              (3-zone min distance)   [front, left, right]   (locked-turn avoidance)
```

## Tuning Parameters

| Parameter | Location | Default | Effect |
|---|---|---|---|
| Safe distance | `path_planner_node.py` → `self.safe_distance` | `0.8 m` | Distance threshold that triggers avoidance (with a further +0.2 m buffer before resuming straight-ahead) |
| Forward speed | `path_planner_node.py` | `0.3` (clear), `0.05` (avoiding) | Linear speed in each state |
| Turn speed | `path_planner_node.py` | `±0.6` | Angular speed while locked into a turn |
| LiDAR samples | `urdf/lidar.xacro` | `180` over ±180° | Scan resolution feeding the zone split |
| LiDAR range | `urdf/lidar.xacro` | `0.15–12.0 m` | Min/max valid distance |

## Prerequisites

- ROS 2 (Jazzy or compatible) with `ros_gz_sim`, `ros_gz_bridge`, `robot_state_publisher`
- Gazebo (`gz` sim)

No extra Python packages are needed for these two nodes specifically (no OpenCV/camera dependency — that's only used by the separate line-follower node).

## Build

```bash
colcon build --packages-select vacuum_bot
source install/setup.bash
```

## Run

These two nodes aren't currently included in `vacuum.launch.py` (only the line follower is). Bring up the simulation as usual, then run them manually:

```bash
# Terminal 1 — sim + robot + bridge
ros2 launch vacuum_bot vacuum.launch.py

# Terminal 2 — obstacle avoidance
ros2 run vacuum_bot lidar_scanner_node.py

# Terminal 3 — path planner
ros2 run vacuum_bot path_planner_node.py
```

Don't also run `line_follower_node.py` at the same time — both it and `path_planner_node.py` publish to the same `/model/vacuum_bot/cmd_vel` topic, and their commands will fight each other.

If you want obstacle avoidance to start automatically with everything else, add both nodes to the `LaunchDescription` in `vacuum.launch.py` (in place of, or alongside, the `line_node` entry).

## Topics

| Topic | Type | Direction |
|---|---|---|
| `/model/vacuum_bot/scan` | `sensor_msgs/LaserScan` | Gazebo → `lidar_scanner_node` |
| `/processed_scan` | `std_msgs/Float32MultiArray` | `lidar_scanner_node` → `path_planner_node` |
| `/model/vacuum_bot/cmd_vel` | `geometry_msgs/Twist` | `path_planner_node` → Gazebo (DiffDrive plugin) |

## Known Limitations

- The direction lock only releases once the front is fully clear again (> 1.0 m), so in a narrow gap the robot can commit to a worse side and scrape past rather than re-evaluating mid-turn.
- Zone splitting is a simple three-way array slice, not angle-aware — if you change the LiDAR's `samples` or FOV in `lidar.xacro`, the zone boundaries in `lidar_scanner_node.py` should be revisited.
- No reverse/backup behavior — if the robot gets close to something on all sides, it will still just crawl forward slowly while turning rather than backing away.

## Restoring Missing Files

```bash
cd vacuum_bot
git status               # confirms what's missing vs. the last commit
git checkout HEAD -- .    # restores package.xml, launch/, config/, and vacuum_bot/*.py
```

Check the diff on `worlds/my_world.sdf` first — it also differs from `HEAD`, so a blanket checkout will overwrite any changes you made there too.
