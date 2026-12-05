#!/usr/bin/env bash
# Start Ratangga (robot.launch.py) on the Pi, for a laptop that starts it over SSH:
#
#     ros2 launch claude_ros dashboard.launch.py robot:=robot@ratangga.local   # on the laptop
#
# which runs, on the Pi:   ~/LLM-Controlled-Robot/tools/robot_up.sh mission:=none ...
# Any arguments are passed on to robot.launch.py. You can also run it by hand on the Pi.
#
# The robot stops (a proper Ctrl+C, so the motors stop and the GPIO pins are freed) when the
# laptop's SSH connection ends: Ctrl+C or closing the dashboard on the laptop.
REPO="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"

# An SSH command doesn't read ~/.bashrc (Ubuntu's returns early when not interactive), so
# load ROS, the workspace and the settings the README puts in ~/.bashrc by hand.
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source "$REPO/ros2_ws/install/setup.bash"
if [ -f ~/.bashrc ]; then
    eval "$(grep -E '^[[:space:]]*export[[:space:]]+(ANTHROPIC_API_KEY|LG_WD|ROS_DOMAIN_ID|ROS_AUTOMATIC_DISCOVERY_RANGE|RMW_IMPLEMENTATION)=' ~/.bashrc)"
fi
export PYTHONUNBUFFERED=1 RCUTILS_COLORIZED_OUTPUT=0

if pgrep -f 'bin/ros2 launch claude_ros robot\.launch\.py' >/dev/null; then
    echo "[robot_up] Ratangga is already running on $(hostname): leaving it as it is."
    exit 0
fi
if [ -z "${ANTHROPIC_API_KEY:-}" ]; then
    echo "[robot_up] No ANTHROPIC_API_KEY in ~/.bashrc: Claude can't drive (README, Step 6)."
fi

# The launch writes to a log file and tail copies it to the laptop: when the connection
# drops, only tail loses its output, never the launch itself.
LOG_DIR=~/.ros/robot_memory/logs
mkdir -p "$LOG_DIR"
LOG="$LOG_DIR/robot_$(date +%Y-%m-%d_%H-%M-%S).log"
echo "[robot_up] Starting Ratangga on $(hostname) (log: $LOG)"
# setsid: its own session, so the SSH hang-up never reaches the robot's nodes directly.
# env --default-signal: bash starts background jobs with Ctrl+C (SIGINT) ignored; undo that,
# so stop_robot's Ctrl+C reaches the launch and it shuts down the nodes properly.
setsid env --default-signal=INT,QUIT ${RATANGGA_LAUNCH:-ros2 launch claude_ros robot.launch.py} \
    "$@" >"$LOG" 2>&1 </dev/null &
robot=$!
tail -n +1 -F "$LOG" 2>/dev/null &
tailer=$!

stop_robot() {
    trap - INT TERM HUP
    echo "[robot_up] Stopping Ratangga..."
    kill -INT "$robot" 2>/dev/null
    for _ in $(seq 100); do                     # up to 10 s for a clean stop
        kill -0 "$robot" 2>/dev/null || break
        sleep 0.1
    done
    kill -TERM "$robot" 2>/dev/null
    kill "$tailer" 2>/dev/null
    exit 0
}
trap stop_robot INT TERM HUP

# The SSH session this was started from, if any: when it ends, the laptop has gone.
session=$PPID
while [ "$session" -gt 1 ] && [[ "$(ps -o comm= -p "$session" 2>/dev/null)" != sshd* ]]; do
    session=$(ps -o ppid= -p "$session" 2>/dev/null | tr -d ' ')
    [ -n "$session" ] || session=1
done

while kill -0 "$robot" 2>/dev/null; do
    if [ "$session" -gt 1 ] && ! kill -0 "$session" 2>/dev/null; then
        stop_robot
    fi
    sleep 0.5
done
kill "$tailer" 2>/dev/null
echo "[robot_up] Ratangga has stopped."
