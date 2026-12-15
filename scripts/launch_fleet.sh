#!/usr/bin/env bash
# Launch the whole fleet in a tmux session "usv":
#   window gz-server : Gazebo server (physics)
#   window gz-gui    : Gazebo GUI (skipped with HEADLESS=1)
#   window usv_N     : one ArduPilot SITL + MAVProxy per vehicle
#
#   bash scripts/launch_fleet.sh                 # vehicles from config/fleet.yaml
#   bash scripts/launch_fleet.sh --count 5       # quick: 5 vehicles in a line
#   HEADLESS=1 bash scripts/launch_fleet.sh      # no Gazebo GUI
#   GZ_RENDER_ENGINE=ogre bash scripts/launch_fleet.sh   # if ogre2 crashes on WSLg
#
# Stop with: bash scripts/stop_fleet.sh
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"

SESSION="${SESSION:-usv}"

command -v gz >/dev/null || { echo "gz not found - run setup/install_linux_deps.sh (or install_wsl_deps.sh on WSL)"; exit 1; }
command -v sim_vehicle.py >/dev/null || { echo "sim_vehicle.py not found (ARDUPILOT_DIR=$ARDUPILOT_DIR)"; exit 1; }
[ -f "$ARDUPILOT_GAZEBO_DIR/build/libArduPilotPlugin.so" ] || { echo "ArduPilotPlugin not built in $ARDUPILOT_GAZEBO_DIR/build"; exit 1; }

if tmux has-session -t "$SESSION" 2>/dev/null; then
  echo "tmux session '$SESSION' already running. Attach: tmux attach -t $SESSION  | stop: bash scripts/stop_fleet.sh"
  exit 1
fi

python3 "$PROJECT_DIR/tools/generate_fleet.py" "$@"
source "$PROJECT_DIR/generated/fleet.env"

GZ_ARGS=(-v "${GZ_VERBOSE:-3}")
if [ -n "${GZ_RENDER_ENGINE:-}" ]; then
  GZ_GUI_ARGS=(--render-engine-gui "$GZ_RENDER_ENGINE")
else
  GZ_GUI_ARGS=()
fi

q() { printf '%q' "$1"; }
# GUI layout with the video recorder button; GZ_GUI_CONFIG=... to use your own
GUI_CONFIG="${GZ_GUI_CONFIG:-$PROJECT_DIR/config/gui.config}"
ENV_CMD="source $(q "$PROJECT_DIR/scripts/env.sh")"

tmux new-session -d -s "$SESSION" -n gz-server \
  "$ENV_CMD; gz sim ${GZ_ARGS[*]} -r -s $(q "$WORLD_FILE"); read -rp 'gz server exited - press enter'"
tmux set-option -t "$SESSION" remain-on-exit on >/dev/null

if [ "${HEADLESS:-0}" != "1" ]; then
  tmux new-window -t "$SESSION:" -n gz-gui \
    "$ENV_CMD; sleep 2; gz sim ${GZ_ARGS[*]} -g ${GZ_GUI_ARGS[*]} --gui-config $(q "$GUI_CONFIG")"
fi

# Let the server load models (and their ArduPilotPlugins) before SITL starts
sleep "${GZ_STARTUP_WAIT:-5}"

for ((i = 0; i < NUM_VEHICLES; i++)); do
  tmux new-window -t "$SESSION:" -n "${VEHICLE_NAMES[$i]}" \
    "bash $(q "$PROJECT_DIR/scripts/launch_sitl.sh") $i"
  sleep "${SITL_STAGGER:-2}"
done

tmux select-window -t "$SESSION:gz-server"
cat <<EOF

Fleet of $NUM_VEHICLES launched in tmux session '$SESSION'.
  Attach          : tmux attach -t $SESSION     (Ctrl-b n / p to switch windows, Ctrl-b d to detach)
  GCS             : QGroundControl / Mission Planner on UDP $GCS_PORT  (sent to $GCS_HOST)
  Fleet commands  : python3 control/fleet_cli.py status
  Manual teleop   : python3 control/teleop.py
  Stop            : bash scripts/stop_fleet.sh
EOF

if [ -t 1 ] && [ "${NO_ATTACH:-0}" != "1" ]; then
  tmux attach -t "$SESSION"
fi
