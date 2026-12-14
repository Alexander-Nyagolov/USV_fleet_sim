#!/usr/bin/env bash
# -----------------------------------------------------------------------------
# One-time install of the simulation toolchain on native Ubuntu 24.04 (Noble),
# e.g. a fresh desktop install or a VM:
#   * ROS 2 Jazzy (ros-base), installed from packages.ros.org if missing
#   * Gazebo Harmonic (gz-sim 8): REUSED from ROS 2 Jazzy's gz_*_vendor packages
#     (no separate gz-harmonic install, which would duplicate it)
#   * ArduPilot (Rover firmware, SITL build) + MAVProxy in ~/venv-ardupilot
#   * ardupilot_gazebo (ArduPilotPlugin), built against the Jazzy Gazebo
#
# Usage:
#   bash setup/install_linux_deps.sh
#
# For WSL2 / Ubuntu 22.04 without ROS, use setup/install_wsl_deps.sh instead.
# -----------------------------------------------------------------------------
set -eo pipefail

ARDUPILOT_DIR="${ARDUPILOT_DIR:-$HOME/ardupilot}"
ARDUPILOT_REF="${ARDUPILOT_REF:-Rover-4.7.3}"
ARDUPILOT_GAZEBO_DIR="${ARDUPILOT_GAZEBO_DIR:-$HOME/ardupilot_gazebo}"
ARDUPILOT_GAZEBO_REF="${ARDUPILOT_GAZEBO_REF:-main}"
ROS_SETUP="${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
JOBS="${JOBS:-$(nproc)}"
PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

log() { printf '\n\033[1;36m==> %s\033[0m\n' "$*"; }

. /etc/os-release
if [ "${VERSION_CODENAME:-}" != "noble" ]; then
  echo "This installer targets Ubuntu 24.04 (noble); found ${PRETTY_NAME:-unknown}."
  echo "For WSL2 / Ubuntu 22.04 use setup/install_wsl_deps.sh."
  exit 1
fi

# --- ROS 2 Jazzy (brings Gazebo Harmonic via its gz_*_vendor packages) -------
if [ ! -f "$ROS_SETUP" ]; then
  log "Installing ROS 2 Jazzy (sudo)"
  sudo apt-get update
  sudo apt-get install -y curl software-properties-common
  sudo add-apt-repository -y universe
  if ! dpkg -s ros2-apt-source >/dev/null 2>&1; then
    ROS_APT_SOURCE_VERSION="$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
      | grep -F '"tag_name"' | awk -F'"' '{print $4}')"
    [ -n "$ROS_APT_SOURCE_VERSION" ] || { echo "Could not look up the ros-apt-source release"; exit 1; }
    tmpdeb="$(mktemp --suffix=.deb)"
    curl -fL -o "$tmpdeb" "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.noble_all.deb"
    sudo dpkg -i "$tmpdeb"
    rm -f "$tmpdeb"
  fi
  sudo apt-get update
  sudo apt-get install -y ros-jazzy-ros-base
fi
[ -f "$ROS_SETUP" ] || { echo "ROS 2 Jazzy not found at $ROS_SETUP"; exit 1; }

log "Base packages (sudo)"
sudo apt-get update
sudo apt-get install -y git curl wget lsb-release gnupg tmux \
  python3-pip python3-venv python3-yaml python3-dev build-essential cmake \
  rapidjson-dev libopencv-dev \
  libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
  gstreamer1.0-plugins-bad gstreamer1.0-libav gstreamer1.0-gl \
  ros-jazzy-ros-gz

# --- ArduPilot ---------------------------------------------------------------
if [ ! -d "$ARDUPILOT_DIR/.git" ]; then
  log "Cloning ArduPilot ($ARDUPILOT_REF) into $ARDUPILOT_DIR"
  git clone https://github.com/ArduPilot/ardupilot.git "$ARDUPILOT_DIR"
fi
cd "$ARDUPILOT_DIR"
git fetch --tags origin
git checkout "$ARDUPILOT_REF"
git submodule update --init --recursive

log "ArduPilot prerequisites (creates ~/venv-ardupilot with MAVProxy, pymavlink)"
Tools/environment_install/install-prereqs-ubuntu.sh -y

# On 24.04 the prereqs live in a venv; use it for the build and our scripts
VENV="$HOME/venv-ardupilot"
# shellcheck disable=SC1091
[ -f "$VENV/bin/activate" ] && source "$VENV/bin/activate"
python -m pip install --upgrade pymavlink pyyaml

log "Building Rover SITL"
./waf configure --board sitl
./waf rover -j"$JOBS"

# --- ardupilot_gazebo plugin (against ROS 2 Jazzy's Gazebo Harmonic) --------
if [ ! -d "$ARDUPILOT_GAZEBO_DIR/.git" ]; then
  log "Cloning ardupilot_gazebo into $ARDUPILOT_GAZEBO_DIR"
  git clone https://github.com/ArduPilot/ardupilot_gazebo.git "$ARDUPILOT_GAZEBO_DIR"
fi
cd "$ARDUPILOT_GAZEBO_DIR"
git fetch origin
git checkout "$ARDUPILOT_GAZEBO_REF"

log "Building ardupilot_gazebo"
# shellcheck disable=SC1090
source "$ROS_SETUP"
mkdir -p build && cd build
GZ_VERSION=harmonic cmake .. -DCMAKE_BUILD_TYPE=RelWithDebInfo
make -j"$JOBS"

# --- Path without spaces (ArduPilot tools mishandle spaces) ------------------
if [ ! -e "$HOME/usv_sim" ]; then
  ln -s "$PROJECT_DIR" "$HOME/usv_sim"
fi

log "Done."
cat <<EOF

Installed:
  Gazebo           : ROS 2 Jazzy vendor (gz sim $(gz sim --versions 2>/dev/null | head -n1))
  ArduPilot        : $ARDUPILOT_DIR  ($ARDUPILOT_REF)
  ardupilot_gazebo : $ARDUPILOT_GAZEBO_DIR
  Project link     : ~/usv_sim -> $PROJECT_DIR

Open a NEW shell, then:
  cd ~/usv_sim && bash scripts/launch_fleet.sh
EOF
