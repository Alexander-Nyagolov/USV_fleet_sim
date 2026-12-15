#!/usr/bin/env bash
# Source this file (scripts do it for you): sets paths for Gazebo + ArduPilot.
#   source scripts/env.sh

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export PROJECT_DIR

# Native Linux with ROS 2 Jazzy: Gazebo Harmonic comes from its gz_*_vendor
# packages, so source ROS when its Gazebo env (GZ_CONFIG_PATH) is not set (tmux windows are fresh shells).
ROS_SETUP="${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
if [ -z "${GZ_CONFIG_PATH:-}" ] && [ -f "$ROS_SETUP" ]; then
  _u=$-; set +u
  # shellcheck disable=SC1090
  source "$ROS_SETUP"
  case $_u in *u*) set -u ;; esac
fi

# ArduPilot python venv (Ubuntu 24.04 install-prereqs puts MAVProxy/pymavlink here)
if [ -f "$HOME/venv-ardupilot/bin/activate" ] && [[ ":$PATH:" != *":$HOME/venv-ardupilot/bin:"* ]]; then
  _u=$-; set +u
  # shellcheck disable=SC1091
  source "$HOME/venv-ardupilot/bin/activate"
  case $_u in *u*) set -u ;; esac
fi

export ARDUPILOT_DIR="${ARDUPILOT_DIR:-$HOME/ardupilot}"
export ARDUPILOT_GAZEBO_DIR="${ARDUPILOT_GAZEBO_DIR:-$HOME/ardupilot_gazebo}"
export GZ_VERSION=harmonic

# Gazebo: ArduPilotPlugin + our models/worlds (+ the stock ardupilot_gazebo assets)
export GZ_SIM_SYSTEM_PLUGIN_PATH="$ARDUPILOT_GAZEBO_DIR/build${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
export GZ_SIM_RESOURCE_PATH="$PROJECT_DIR/generated/models:$PROJECT_DIR/models:$PROJECT_DIR/generated/worlds:$ARDUPILOT_GAZEBO_DIR/models:$ARDUPILOT_GAZEBO_DIR/worlds${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"

# This project's own Gazebo plugins (bash plugins/build.sh)
export GZ_SIM_SYSTEM_PLUGIN_PATH="$PROJECT_DIR/plugins/build:$GZ_SIM_SYSTEM_PLUGIN_PATH"

# Optional gz-waves (setup/install_waves.sh): wave field + hull-mesh hydrodynamics
export GZ_WS="${GZ_WS:-$HOME/gz_ws}"
if [ -d "$GZ_WS/install/lib" ]; then
  export GZ_SIM_SYSTEM_PLUGIN_PATH="$GZ_WS/install/lib:$GZ_SIM_SYSTEM_PLUGIN_PATH"
  export GZ_GUI_PLUGIN_PATH="$GZ_WS/install/lib${GZ_GUI_PLUGIN_PATH:+:$GZ_GUI_PLUGIN_PATH}"
  export LD_LIBRARY_PATH="$GZ_WS/install/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
  export GZ_SIM_RESOURCE_PATH="$GZ_SIM_RESOURCE_PATH:$GZ_WS/src/asv_wave_sim/gz-waves-models/models:$GZ_WS/src/asv_wave_sim/gz-waves-models/world_models"
fi

# Hybrid-graphics laptops (NVIDIA PRIME "on-demand"): programs draw on the
# integrated GPU unless asked. Send Gazebo (GUI and render cameras) to the
# NVIDIA GPU when its driver is loaded. GZ_GPU=integrated keeps the default.
if [ "${GZ_GPU:-auto}" != "integrated" ] && [ -e /proc/driver/nvidia/version ] \
   && grep -qs '^nvidia ' /proc/modules && ! grep -qi microsoft /proc/version 2>/dev/null; then
  export __NV_PRIME_RENDER_OFFLOAD=1
  export __GLX_VENDOR_LIBRARY_NAME=nvidia
  export __VK_LAYER_NV_optimus=NVIDIA_only
  [ -f /usr/share/glvnd/egl_vendor.d/10_nvidia.json ] && \
    export __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
fi

# ArduPilot tools (sim_vehicle.py)
case ":$PATH:" in
  *":$ARDUPILOT_DIR/Tools/autotest:"*) ;;
  *) export PATH="$ARDUPILOT_DIR/Tools/autotest:$HOME/.local/bin:$PATH" ;;
esac

# On WSL2: Windows host IP as seen from WSL2 (NAT mode) – where QGroundControl / Mission
# Planner listen. Override with GCS_HOST=... if you use mirrored networking or a
# GCS on another machine.
if [ -z "${GCS_HOST:-}" ]; then
  if grep -qi microsoft /proc/version 2>/dev/null; then
    GCS_HOST="$(ip route show default | awk '{print $3; exit}')"
  else
    GCS_HOST=127.0.0.1
  fi
fi
export GCS_HOST
