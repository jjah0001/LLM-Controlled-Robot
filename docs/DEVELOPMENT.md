# Development guide

How the code is built, wired and tuned. The robot's own identity (who it is, its senses,
personality and memory) is in [`../CLAUDE.md`](../CLAUDE.md), which `claude_agent_node`
loads as Claude's system prompt at start-up.

## What this is

A Raspberry Pi differential-drive robot whose navigation decisions come from Claude.
It fuses an **RPi Camera**, a **Witmotion/M1CT D05 dTOF LiDAR** (360°, `/scan`) and a
**front HC-SR04 ultrasonic** sensor, asks Claude where to go, and drives an L298N motor
board with smooth, continuous motion.

- ROS 2 **Jazzy** on Ubuntu 24.04 (Raspberry Pi), Python `ament_python` packages.
- Workspace: `ros2_ws/` (build there, never at the repo root).
- LiDAR driver: [`jjah0001/D05_lidar`](https://github.com/jjah0001/D05_lidar) (`m1ct_d2`
  package, C++), pulled in with `ros2_ws/robot.repos`. Camera driver: `camera_ros`.

## Architecture (the one rule that matters)

**Claude never drives the motors directly.** It runs slowly (one decision every ~2 s plus API
latency); a local controller runs at 20 Hz and owns smoothness and safety.

```
 /scan (LaserScan, m1ct_d2) ─────┐
 ultrasonic/range (Range) ───────┤
 /cliff (JSON, optional) ────────┤
                                 ▼
                  motion_controller_node (20 Hz)  ──► /cmd_vel ──► motor_driver_node ──► L298N
                   fuse sensors, ramp velocity,         (Twist)     twist→wheel PWM,
                   slow/stop near obstacles,                        0.5 s watchdog
                   steer off walls, e-stop
                     ▲                │
      /claude/intent │                │ /perception/summary (JSON, 5 Hz)
      (JSON String)  │                ▼
                  claude_agent_node (background thread, ~0.5 Hz)
                     ▲   camera frame + fused distances → Claude API → intent
 /camera/image_raw ──┘   (camera_ros)
```

- **Decision** (`claude_ros/intent.py`): `{"linear": -1..1, "angular": -1..1, "turn_deg",
  "distance_m", "head_deg", "travel_m", "duration_s", "stop_distance_m", "reason", "say",
  "note", "floor", "plan", "mission_status"}`. `plan` is handed back in the next request as
  `your_plan_from_last_decision`, and each history entry gets a `then` (flags, clearance and
  heading after it) so Claude sees what its last move led to. Motion values are fractions of the
  controller's `max_linear` / `max_angular` (`angular > 0` = turn left) and go to
  `/claude/intent`; `say` goes to
  `/claude/say`; `note` is saved to memory. Claude's reply is constrained to this schema with
  structured outputs (`output_config.format`).
- **Missions**: the `mission` parameter sets the first one; a String on `/claude/mission`
  replaces it at any time (`ros2 run claude_ros mission`, `claude_ros/mission_cli.py`). The
  topic is deliberately not latched, so an old mission can't restart by itself when the robot
  starts; the CLI waits for the agent's subscription instead. The mission is sent in each
  request (`mission`: task, elapsed_s, decisions_so_far), not in the system prompt, and a new
  one clears the history and plan. `intent.mission_text` maps "", "none", "stop", "wait",
  "idle" and "cancel" to no mission. With no mission, or once Claude returns
  `mission_status` "done" or "cannot" (the decision is then replaced by a stop), the decision
  loop makes no API calls until a new mission arrives. `/claude/mission_status` (latched JSON
  `{mission, status, detail}`) reports waiting / working / done / cannot. A reply to an
  earlier mission that arrives after a new one is dropped. A `say` repeated within 60 s is
  not spoken again.
- **Identity and memory**: the system prompt is the repo-root `CLAUDE.md` (found via the
  `persona_file` parameter, `$ROBOT_PERSONA_FILE`, or by walking up from the installed source,
  which works with `colcon build --symlink-install`) plus the operating rules in
  `claude_agent_node.py`. Notes are appended to `memory_file`
  (`~/.ros/robot_memory/notes.jsonl`) and the latest `memory_recall` notes go into every request.
  Delete that file to make the robot forget.
- An intent holds for `duration_s`, so motion continues between decisions. When it expires
  (API down, slow, refused) the controller ramps smoothly to a stop. The agent measures the
  real time between open-ended decisions (`expected_next_decision_s` in Claude's input) and
  `intent.hold_until_next` stretches open-ended motion to cover it, so the robot doesn't
  stop between decisions.
- Claude's input includes `free_path_by_turn_m` (`perception.free_path_by_turn`): for each
  turn from -170 to +180 degrees in 10 degree steps, the free distance straight ahead after
  turning in place by that much, through the same corridor the safety layer checks
  (`corridor_clearance`, which ignores points in the side margin that are level with the
  body). It finds gaps the eight 45 degree sectors are too coarse to show.
- `stop_distance_m` (0.15-0.6 m, 0 = `stop_distance` from `robot.yaml`) is Claude's choice of
  how close the safety layer lets it get, per decision; `control.limits_for` moves the
  slow-down zone with it. The speed-aware emergency stop applies whatever it chooses.
- A non-zero `travel_m` (0..2) with `head_deg` (-180..180) is a **waypoint**, the normal way
  to move. `control.steer_to` steers toward `head_deg` (relative to the heading when the
  intent began, measured by LiDAR scan matching) at `steer_gain` while rolling at `|linear|`
  (default 0.5), slowed by `cos(error)`, and tapers to a stop over the last of `travel_m`
  (dead-reckoned odometry, so legs are kept short). Only an error over `spin_above` (60
  degrees) turns in place first; it starts rolling again below `roll_below` (45 degrees). It
  is not a goal: the agent keeps deciding while it moves, and the next waypoint restarts the
  leg without stopping. A leg that hasn't finished after `WAYPOINT_TIMEOUT_S` stops. The
  summary's `active_intent.waypoint` shows the heading and distance left. A waypoint wins
  over `turn_deg` / `distance_m`.
- A non-zero `turn_deg` (-180..180) is a fixed turn: in place, at `|angular|` (default 0.5).
  A non-zero `distance_m` (-1..2) is a fixed distance: straight, at `|linear|` (default 0.4),
  holding the heading it started on (`heading_hold_gain`). Both are **goals**: they slow near
  the end and stop by themselves however long Claude takes to answer, and the agent doesn't
  ask Claude again until the summary's `goal` is null (finished) and the robot is still.
- Goals are closed loop, because the motors are open loop (no encoders) and the same command
  moves the robot very differently on carpet and hard floor. For each goal the controller:
  1. measures the move with the LiDAR against the scan taken where the goal started
     (`perception.estimate_rotation` with a `guess` for turns, `perception.estimate_drive`
     for distances, which fits distance and heading together, since chaining scan-to-scan
     rotation estimates while driving drifts about 5 degrees per metre);
  2. stops early by the coast learned for the current floor (`calibration.plan`);
  3. waits until it has stopped (`settle_s`, and no motion seen for 0.4 s), learns the coast
     from the first move, and if the result is off by more than `turn_correct_deg` /
     `drive_correct_m` makes up to `max_corrections` slow corrections;
  4. reports the result in the summary's `last_goal` and logs `Turn done:` / `Drive done:`.
  If a move times out without the safety layer holding it back, it is still checked and
  corrected; if the safety layer blocked it, it ends as `blocked`.
- **Stalls, in every kind of move** (`_watch_motion`, `stall.py`): while the wheels are driven
  and the safety layer isn't holding them, each `stall_window_s` the scan from the start of the
  window is compared with the current one by `perception.moved_since`: moved = turned at
  least 3 deg, or scan matching or the corridor clearance in the direction of travel shows
  2 cm. "Stayed put" needs that clearance at both ends of the window (within 5 m), because a
  bare corridor looks the same all along it; otherwise the verdict is None and nothing
  changes. A stall switches to carpet power (`auto_carpet_on_stall`), adds
  `stall_boost_step_pct` on `/motor_driver/boost` (std_msgs/Float32; the motor driver adds it
  to its minimum duty, capped at `max_duty`, and restarts the start kick) and flags
  `stalled`. Still stalled at `stall_boost_max_pct`: the move stops (a goal ends as `stuck`)
  and the summary flags `stuck` for 10 s. `stall_boost_ease_after_s` of free driving takes
  `stall_boost_ease_pct` off; switching to `hard_floor` drops the boost. The summary carries
  `power_boost_pct`, and `/motor_driver/power` carries `boost_pct`.
- Scan matching only knows angles modulo 360 degrees, and a fast spin between two scans can
  match the wrong way round, so the robot used to lose count of whole turns (spin 370, log
  10). Three guards stop that: each scan-to-scan match searches around the turn predicted
  from the command and the learned `turn_rate_scale` instead of around zero; the commanded
  turn rate is scaled down so the real spin stays under `max_real_turn_rate` (1.5 rad/s, about
  17 degrees per scan at 5 Hz); and a turn whose commands predict more than three times the
  move plus 90 degrees while the LiDAR measures far less is stopped and reported as
  `lost_count`.
- What is learned (`claude_ros/calibration.py`) is kept per floor (`surface` from
  `/motor_driver/power`): turn and drive speed scales (real / commanded, used between scans and
  when the LiDAR is down) and turn and drive coasts. It is saved to `calibration_file`
  (`~/.ros/robot_memory/motion_calibration.json`), so delete that file to relearn. In a
  simulated room with laggy, slipping motors (3x turn rate, up to 0.5 s coast), goals end
  within 1-2 degrees and 1-2 cm on average, against 4-23 degrees for the old fixed lead.
- Outside goals, heading is measured by matching each scan against the previous one. A goal
  in a scene the LiDAR can't pin down (a long bare corridor, or no LiDAR) falls back to the
  commanded motion times the learned scale, is not corrected, and reports `measured_by:
  "commanded (rough)"`. The summary's `heading`
  (`heading_deg`, `turned_recently_deg` over `turn_window_s`, `measured_by`) shows Claude
  which way it faces and whether it is going round in circles.
- Safety lives only in `claude_ros/control.py`; prompts are not a safety mechanism.

### Map and dashboard

```
 robot (Pi)                                                      laptop (ROS 2 Jazzy Desktop)
 motion_controller ── /odom ──► mapper ── /map, /mapper/pose, ──►  dashboard (Qt window)
 /scan ──────────────────────►  (4 Hz)    /mapper/path, /mapper/scan    │  rviz2 (optional)
 camera ─ /camera/image_raw ─► camera_preview ─ /camera/preview/compressed ─►│
 claude_agent ─ /claude/decision, say, note, mission_status ──────────────►│
             ◄─ /claude/mission, /claude/intent (STOP), /motor_driver/surface ┘
```

- `motion_controller_node` publishes `/odom` (frame `odom` → `base_link`): the position is
  integrated from its LiDAR-measured heading and odometer (`_publish_odom`, every tick).
- `mapper_node` + `claude_ros/mapping.py` (pure numpy): a log-odds occupancy grid
  (`resolution_m`, `size_m` centred on the start). Each update takes the latest scan, predicts
  the pose as `correction ∘ odom`, refines it by scan-to-map matching (`OccupancyMap.match`: a
  coarse search over ±10 cm / ±6° with nearest-cell lookups, then a finer one with bilinear
  lookups, on a likelihood field that fades over three cells from each wall; kept only if the
  mean fit is at least `match_min_fit`, with a slight preference for the guess so a bare wall
  can't let it slide) and inserts it (free cells along each beam, a hit at its end). It skips
  matching while the odometry says the robot hasn't moved, and skips scans taken while turning
  faster than `max_turn_rate_for_mapping`. `/map` is cropped to the known area and published
  at `publish_rate_hz`. `/mapper/save` writes map_server `.pgm` + `.yaml` to `save_dir`. About
  55 ms per update on a Pi 4. The LiDAR mounting comes from the `motion_controller` section of
  `robot.yaml`: `robot.launch.py` copies it in (`_lidar_mounting`).
- `camera_preview_node` subscribes to the raw camera only while `/camera/preview/compressed`
  has subscribers, and sends 480 px JPEGs at 5 fps: raw frames are too big for Wi-Fi.
- `dashboard_node` (laptop): `RobotLink` (the ROS node, spun in a background thread) keeps the
  latest of everything under a lock; the Qt window (`python_qt_binding`, from ROS 2 Desktop)
  polls `RobotLink.snapshot()` 10 times a second. Logic without Qt or ROS is in
  `claude_ros/dashboard.py` (event log, map colours, view fit/zoom, reading formats). STOP
  publishes a stop intent and the mission `stop`.
- `dashboard.launch.py robot:=user@host` starts the robot over SSH (ROS 2 launch can't start
  processes on another machine). On the Pi, `tools/robot_up.sh` loads ROS, the workspace and
  the exports from `~/.bashrc` (which returns early for non-interactive shells), runs
  `robot.launch.py` in its own session (`setsid`, with SIGINT restored by `env
  --default-signal`, since bash starts background jobs with it ignored) writing to
  `~/.ros/robot_memory/logs/`, streams the log back with `tail -F`, and sends the launch a
  SIGINT when its SSH session process goes away. The dashboard node has `on_exit=Shutdown`, so
  closing the window ends the SSH connection and with it the robot.
- `fake_robot_node`: a simulated flat (ray-cast LiDAR, pseudo-3D camera, odometry with 4 %
  turn and 6 % distance errors) publishing the robot's topics, for `demo:=true`. It exits if a
  `motion_controller` node is on the network.

## Packages

| Package | Executables | Notes |
|---|---|---|
| `claude_ros` | `claude_agent_node`, `motion_controller_node`, `mapper`, `camera_preview`, `mission`, `dashboard`, `fake_robot` | The brain, local controller, mapper and the laptop dashboard. Launch files (`robot.launch.py` on the robot, `dashboard.launch.py` on the laptop), `config/robot.yaml` and `rviz/ratangga.rviz` live here. |
| `motor_driver` | `motor_driver_node`, `keyboard_controller` | L298N driver on `/cmd_vel`; keyboard teleop for testing. |
| `ultrasonic_control` | `ultrasonic_publisher`, `cliff_publisher`, `motor_driver` (legacy) | Publishes `ultrasonic/range` and the IR edge sensors on `/cliff` (`use_cliff:=true`). The legacy `motor_driver` here is an old drive-until-obstacle demo; **never run it alongside `motor_driver_node`** (same GPIO pins). |
| `py_hello_world` | `hello_pub`, `hello_sub` | ROS tutorial, unused by the robot. |

Pure logic is kept free of ROS imports so it unit-tests anywhere:
`claude_ros/perception.py` (scan → sectors/clearances, sensor fusion),
`claude_ros/control.py` (ramping, speed caps, avoidance, e-stop, edges),
`ultrasonic_control/cliff.py` (edge sensor debounce),
`claude_ros/intent.py` (schema + validation), `claude_ros/memory.py` (note store),
`claude_ros/mapping.py` (occupancy grid, scan matching, map files), `claude_ros/dashboard.py`
(dashboard logic),
`motor_driver/kinematics.py` (twist → wheel duty).
Put new logic there and keep the `*_node.py` files as thin ROS wiring.

## Build, run, test

```bash
cd ros2_ws
vcs import src < robot.repos              # D05 LiDAR driver + camera_ros (first time)
sudo apt install ros-jazzy-cv-bridge python3-opencv python3-numpy
pip install --break-system-packages -U anthropic "brotli>=1.2"   # or use a venv visible to ROS
# brotli: Ubuntu's 1.1 can't decode the API's compressed replies; the SDK reports "Connection error"
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --continue-on-error   # camera_ros fails until libcamera is built (README)
source install/setup.bash

export ANTHROPIC_API_KEY=sk-ant-...
ros2 launch claude_ros robot.launch.py                       # everything
ros2 launch claude_ros robot.launch.py use_agent:=false      # no Claude (bench test)
ros2 launch claude_ros robot.launch.py mission:="Find the kitchen" model:=claude-haiku-5-5
```

Tests (no ROS or Pi needed):

```bash
cd ros2_ws/src/claude_ros && python3 -m pytest -q test/
cd ros2_ws/src/motor_driver && python3 -m pytest -q test/test_wheels.py
cd ros2_ws/src/ultrasonic_control && python3 -m pytest -q test/test_cliff.py
```

Useful checks on the robot:
- `ros2 topic echo /perception/summary`: fused view the agent sees (sectors, clearances, flags).
- `ros2 topic pub --once /claude/intent std_msgs/String "{data: '{\"linear\":0.5,\"angular\":0.2,\"duration_s\":3,\"reason\":\"test\"}'}"`:
  drive by hand through the same safety layer, with the agent disabled. Add `\"turn_deg\":90`
  (and `linear` 0) to turn 90 degrees left and stop, or `\"distance_m\":0.5` to drive half a
  metre and stop. Measure the real result with a tape and compare it with the `Turn done` /
  `Drive done` log line.
- `ros2 run motor_driver keyboard_controller`: raw teleop (bypasses the safety layer; only with
  the motion controller stopped, since both publish `/cmd_vel`).

## Configuration

All tunables live in `ros2_ws/src/claude_ros/config/robot.yaml`, one section per node.
Most important on a new robot:
1. **LiDAR orientation**: `lidar_yaw_offset_deg` / `lidar_reverse`. Put a box in front and check
   `lidar_sectors_m.front` drops; put it on the left and check `left` drops.
2. **Footprint**: `lidar_to_front_m`, `lidar_to_rear_m`, `robot_half_width_m`.
3. **Motors**: `max_wheel_speed_mps` (measure), `track_width_m`, `invert_left` /
   `invert_right`, and motor power: `hard_floor_min_duty` / `carpet_min_duty` (lowest duty that
   still turns the wheels on each surface), `surface`, `max_duty`. See the README's
   "Motor power" section; all of these can be changed live with `ros2 param set`.
4. **Agent**: `model` (default `claude-opus-5-5`; `claude-haiku-5-5` for lower latency/cost),
   `effort`, `decision_period_s`, `mission`, `persona_file`, `memory_file`, `memory_recall`.
5. **Personality**: edit the repo-root `CLAUDE.md`; restart the agent to apply.

## Hardware facts

- BCM pins: L298N IN1=17, IN2=22, ENA=18 (left), IN3=23, IN4=24, ENB=19 (right);
  HC-SR04 TRIG=4, ECHO=27 (ECHO is 5 V: use a divider to 3.3 V); IR edge sensors
  front_left=5, front_right=6 (3.3 V powered, `cliff_publisher`, `use_cliff:=true`).
- LiDAR on `/dev/ttyUSB0` @ 230400; install `sc_mini.rules` from the driver repo for permissions.
- The robot uses a Raspberry Pi 4 on Ubuntu 24.04. `RPi.GPIO` comes from `python3-rpi-lgpio` (a
  drop-in that uses `/dev/gpiochip*`); the README's "GPIO setup" gives the user access via
  `dialout`. `tools/gpio_check.py` checks the library, permissions and every robot pin without ROS.
  Under lgpio only one process can hold a pin.

## Gotchas

- The `m1ct_d2` driver reports "no return" as `0.0` (not `inf`), publishes angles 0..2π, and
  names its node `c1ct_d2` (so its `params/m1ct_d2.yaml` never applies). The launch file renames
  it to `lidar` and passes parameters from `robot.yaml`; `perception.scan_to_polar` drops the zeros.
- The ultrasonic follows REP 117: `+inf` = nothing in range. A silent topic means a faulty sensor.
- `/cmd_vel` must have exactly one publisher while driving (the motion controller).
- Edges: the LiDAR plane and the front ultrasonic cannot see a drop. With `use_cliff:=true`,
  `control.step` zeroes speed toward a drop seen on `/cliff` immediately (no ramp), and blocks
  all travel if `/cliff` goes silent (fail-safe). Turning in place and backing away stay
  allowed. `cliff_publisher` debounces towards "drop", starts as "drop" until the floor is seen,
  and pulls the inputs towards the drop level so a loose wire stops the robot. The controller
  also ticks straight away when a new edge arrives. Without the sensors, only Claude's camera
  can spot stairs.
- Real speed: every non-zero wheel command gets at least `min_duty`, so the robot can move
  several times faster than commanded. The motion controller measures the real approach speed
  from successive readings (`motion_controller_node.closing_speed`): ahead from the LiDAR and
  the ultrasonic (the faster of the two), behind from the LiDAR. It isn't measured while the
  robot turns faster than `TURNING_RADPS`, because the nearest thing ahead then jumps between
  objects and reads as a fast approach (false emergency stops in curves). In either direction of travel
  `control.step` scales the command down when that speed exceeds the clearance cap
  (`overspeed_front` / `overspeed_rear`), and the emergency stop fires at `hard_stop_distance`
  plus `stopping_distance(max(commanded, measured))` (`reaction_time_s`, `brake_decel`). Where
  the learned `drive_scale` is above 1, the commanded `max_linear` is lowered to match.
- Motor duty: a wheel's duty rises at most `duty_rise_per_s` (`kinematics.DutySlew`), so a
  start no longer steps from 0 to `min_duty` in one tick; falling duty is never delayed. With
  `brake_on_stop`, a stopped wheel is shorted through the L298N (enable high, inputs low)
  instead of coasting. The motors brake only when stopped, not while slowing down.
- Motor start kick: `kick_s` > 0 gives a `kick_duty` burst when a wheel starts or reverses
  (`kinematics.StartKick`, applied after the slew limit). The watchdog re-applies the last
  command every 0.1 s so it ends on time.
- Motor power: turning on the spot (the two sides in opposite directions,
  `kinematics.is_spin`) uses at least `*_spin_min_duty`, because skid steering scrubs the
  wheels sideways; driving and curving use `*_min_duty` (`kinematics.command_min_duty`). An
  explicit `min_duty` override applies to both. `tools/find_min_duty.py` measures both with the
  robot's own sensors. `motor_driver_node` validates live parameter changes (`surface`,
  `*_min_duty`, `*_spin_min_duty`, `min_duty`, `max_duty`) and publishes the active setting latched on
  `/motor_driver/power`. Ratangga can request a surface via the decision's `floor` field, which
  the agent publishes on `/motor_driver/surface`.
- Claude API: Python `anthropic` SDK, structured outputs, `fallbacks: "default"` with the
  `server-side-fallback-2026-07-01` beta on models that support it. Handle `stop_reason ==
  "refusal"` and API errors by publishing a stop intent; never block the ROS executor on the API.
- Don't commit `build/`, `install/` or `log/`.
- Don't name a node attribute after one rclpy's `Node` already uses (`_clients`,
  `_publishers`, `_subscriptions`, `_timers`, ...): overwriting `_clients` made the executor
  crash with `'str' object has no attribute '_executor_event'`.
- `docs/media/dashboard_demo.mp4` / `.gif` were recorded from the real dashboard window
  against `fake_robot` with `QT_QPA_PLATFORM=offscreen` and `QWidget.grab()`, then encoded
  with ffmpeg.
