#!/usr/bin/env bash
# Start ONE ArduPilot Rover (boat) SITL instance connected to Gazebo via JSON.
#   bash scripts/launch_sitl.sh <instance-index>
# Normally called by launch_fleet.sh. Requires generated/fleet.env.
#
# Env options:
#   SITL_CONSOLE=1   open the MAVProxy console window
#   SITL_MAP=1       open the MAVProxy map window
#   SITL_WIPE=1      wipe stored params/EEPROM (-w) - do this after changing .parm files
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
source "$PROJECT_DIR/generated/fleet.env"

I="${1:?usage: launch_sitl.sh <instance>}"
NAME="${VEHICLE_NAMES[$I]}"
PARAMS="${VEHICLE_PARAMS[$I]}"
FRAME="${VEHICLE_FRAMES[$I]}"
SYSID=$((I + 1))
API_PORT=$((14560 + 10 * I))
TELEOP_PORT=$((14561 + 10 * I))

RUN_DIR="$PROJECT_DIR/generated/sitl/$NAME"
mkdir -p "$RUN_DIR"

EXTRA=()
IFS=',' read -r -a PARAM_FILES <<< "$PARAMS"
for f in "${PARAM_FILES[@]}"; do EXTRA+=(--add-param-file="$f"); done
[ "${SITL_CONSOLE:-0}" = "1" ] && EXTRA+=(--console)
[ "${SITL_MAP:-0}" = "1" ] && EXTRA+=(--map)
[ "${SITL_WIPE:-0}" = "1" ] && EXTRA+=(-w)

echo "Starting SITL $NAME: frame=$FRAME instance=$I sysid=$SYSID json=$((9002 + 10 * I)) gcs=$GCS_HOST:$GCS_PORT"

# --model JSON  : physics comes from Gazebo (ArduPilotPlugin) over UDP 9002+10*I
# -f $FRAME     : Rover boat frame defaults (motorboat = steering+throttle,
#                 motorboat-skid = two thrusters), set by sitl_frame in fleet.yaml
# --custom-location : MUST equal the Gazebo world origin (both come from fleet.yaml)
exec sim_vehicle.py \
  -v Rover -f "$FRAME" --model JSON \
  -I "$I" --sysid "$SYSID" \
  --custom-location="$HOME_LOCATION" \
  --use-dir="$RUN_DIR" \
  --no-rebuild \
  --out="udp:$GCS_HOST:$GCS_PORT" \
  --out="udp:127.0.0.1:$API_PORT" \
  --out="udp:127.0.0.1:$TELEOP_PORT" \
  "${EXTRA[@]}"
