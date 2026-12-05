# claude_ros

Claude as the navigation brain of a differential-drive robot, with a local controller that
keeps the motion smooth and safe between Claude's decisions.

| Node | Rate | Role |
|---|---|---|
| `motion_controller_node` | 20 Hz | Fuses `/scan` (D05 dTOF LiDAR) and `ultrasonic/range`, executes the latest Claude intent with acceleration limits, slows/stops near obstacles, steers away from walls, publishes `/cmd_vel` and `/perception/summary`. |
| `claude_agent_node` | ~0.5 Hz | Sends the camera frame, `/perception/summary` and memory notes to Claude with the repo's `CLAUDE.md` as the system prompt; publishes motion on `/claude/intent`, speech on `/claude/say`, each decision on `/claude/decision`, and saves notes. |
| `mapper` | 4 Hz | Builds an occupancy-grid map from `/scan` and `/odom`, lining each scan up with the map (scan matching) to correct the odometry's drift. Publishes `/map`, `/mapper/pose`, `/mapper/path`, `/mapper/scan`; services `/mapper/reset`, `/mapper/save`. |
| `camera_preview` | 5 Hz | Small JPEG copy of the camera on `/camera/preview/compressed`, only while something subscribes (for the dashboard over Wi-Fi). |
| `dashboard` | 10 Hz | **Runs on a laptop.** Qt window: missions, STOP, the map, camera, sensors and Claude's decisions. `ros2 launch claude_ros dashboard.launch.py` |
| `fake_robot` | 20 Hz | A pretend robot in a pretend flat, for trying the dashboard: `dashboard.launch.py demo:=true`. |
| `mission` | - | Command line: `ros2 run claude_ros mission "Find a ball"`. |

See the repository's `docs/DEVELOPMENT.md` for the full architecture, setup and tuning guide.

## Quick start

```bash
cd ros2_ws
vcs import src < robot.repos
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --continue-on-error; source install/setup.bash
export ANTHROPIC_API_KEY=sk-ant-...
ros2 launch claude_ros robot.launch.py
```

`robot.launch.py` (on the robot) arguments: `use_lidar`, `use_camera`, `use_agent`,
`use_cliff`, `use_map` (true/false), `lidar_port`, `surface` (`hard_floor`/`carpet`),
`min_duty`, `max_duty`, `kick_duty`, `kick_s`, `model`, `mission`, `params_file`.

`dashboard.launch.py` (on a laptop with ROS 2 Jazzy Desktop) arguments: `robot` (`user@host`:
start the robot over SSH with `tools/robot_up.sh`), `robot_args` (passed to
`robot.launch.py`, default `mission:=none`), `robot_repo`, `rviz`, `demo`, `demo_mission`.

## Topics

| Topic | Type | Direction |
|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | in (m1ct_d2) |
| `ultrasonic/range` | `sensor_msgs/Range` | in (ultrasonic_control) |
| `/cliff` | `std_msgs/String` (JSON) | in (cliff_publisher, IR edge sensors, `use_cliff:=true`) |
| `/camera/image_raw` | `sensor_msgs/Image` | in (camera_ros) |
| `/claude/intent` | `std_msgs/String` (JSON) | agent → controller |
| `/claude/say` | `std_msgs/String` | agent → (a text-to-speech node) |
| `/claude/note` | `std_msgs/String` | agent → (each new memory note) |
| `/perception/summary` | `std_msgs/String` (JSON) | controller → agent |
| `/cmd_vel` | `geometry_msgs/Twist` | controller → motor_driver |
| `/motor_driver/surface` | `std_msgs/String` | agent → motor_driver (`hard_floor`/`carpet`) |
| `/motor_driver/power` | `std_msgs/String` (JSON, latched) | motor_driver → agent, dashboard |
| `/claude/mission` | `std_msgs/String` | mission CLI, dashboard → agent |
| `/claude/mission_status` | `std_msgs/String` (JSON, latched) | agent → mission CLI, dashboard |
| `/claude/decision` | `std_msgs/String` (JSON) | agent → dashboard (motion, reason, plan) |
| `/odom` | `nav_msgs/Odometry` | controller → mapper (LiDAR-measured heading and distance) |
| `/map` | `nav_msgs/OccupancyGrid` (latched) | mapper → dashboard, RViz |
| `/mapper/pose`, `/mapper/path` | `geometry_msgs/PoseStamped`, `nav_msgs/Path` | mapper → dashboard, RViz |
| `/mapper/scan` | `sensor_msgs/PointCloud2` | mapper → dashboard, RViz (latest scan on the map) |
| `/camera/preview/compressed` | `sensor_msgs/CompressedImage` | camera_preview → dashboard |

## Changing the behaviour

See the repository README for LiDAR, camera, edge sensor and motor power setup.

Edit the repository's `CLAUDE.md` to change who the robot is (personality, goals, how it
speaks and what it remembers). Set the current task with `mission` in `config/robot.yaml` or
on the command line (`mission:="Follow the person in front of you"`). The decision schema in
`intent.py` is the contract with the controller; change both sides together.
