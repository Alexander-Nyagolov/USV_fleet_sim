#!/usr/bin/env bash
# -----------------------------------------------------------------------------
# One-time install of the simulation toolchain inside WSL2 Ubuntu 22.04:
#   * Gazebo Harmonic (gz-sim 8)
#   * ArduPilot (Rover firmware, SITL build)
#   * ardupilot_gazebo (ArduPilotPlugin for Gazebo Harmonic)
#
# Usage (inside the Ubuntu shell):
#   bash setup/install_wsl_deps.sh
#
# Override install locations / versions with env vars, e.g.
#   ARDUPILOT_REF=Rover-4.5 bash setup/install_wsl_deps.sh
# -----------------------------------------------------------------------------
set -euo pipefail

ARDUPILOT_DIR="${ARDUPILOT_DIR:-$HOME/ardupilot}"
ARDUPILOT_REF="${ARDUPILOT_REF:-Rover-4.7.3}"     # tag/branch; pin this for the team
ARDUPILOT_GAZEBO_DIR="${ARDUPILOT_GAZEBO_DIR:-$HOME/ardupilot_gazebo}"
ARDUPILOT_GAZEBO_REF="${ARDUPILOT_GAZEBO_REF:-main}"
JOBS="${JOBS:-$(nproc)}"

log() { printf '\n\033[1;36m==> %s\033[0m\n' "$*"; }

if ! grep -q "22.04" /etc/os-release; then
  echo "WARNING: this script is tested against Ubuntu 22.04 (Jammy)." >&2
fi

log "Base packages"
sudo apt-get update
sudo apt-get install -y git curl wget lsb-release gnupg tmux \
  python3-pip python3-yaml python3-dev build-essential cmake

# --- Gazebo Harmonic ---------------------------------------------------------
if ! command -v gz >/dev/null 2>&1; then
  log "Installing Gazebo Harmonic"
  sudo curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
    --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
    | sudo tee /etc/apt/sources.list.d/gazebo-stable.list >/dev/null
  sudo apt-get update
  sudo apt-get install -y gz-harmonic
else
  log "Gazebo already installed: $(gz sim --versions 2>/dev/null | head -n1 || echo unknown)"
fi

# --- ArduPilot ---------------------------------------------------------------
if [ ! -d "$ARDUPILOT_DIR/.git" ]; then
  log "Cloning ArduPilot ($ARDUPILOT_REF) into $ARDUPILOT_DIR"
  git clone https://github.com/ArduPilot/ardupilot.git "$ARDUPILOT_DIR"
fi
cd "$ARDUPILOT_DIR"
git fetch --tags origin
git checkout "$ARDUPILOT_REF"
git submodule update --init --recursive

log "ArduPilot prerequisites (installs MAVProxy, pymavlink, toolchain)"
Tools/environment_install/install-prereqs-ubuntu.sh -y
# shellcheck disable=SC1090
source "$HOME/.profile" || true

log "Building Rover SITL"
./waf configure --board sitl
./waf rover -j"$JOBS"

# --- ardupilot_gazebo plugin -------------------------------------------------
log "ardupilot_gazebo build dependencies"
sudo apt-get install -y libgz-sim8-dev rapidjson-dev libopencv-dev \
  libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
  gstreamer1.0-plugins-bad gstreamer1.0-libav gstreamer1.0-gl

if [ ! -d "$ARDUPILOT_GAZEBO_DIR/.git" ]; then
  log "Cloning ardupilot_gazebo into $ARDUPILOT_GAZEBO_DIR"
  git clone https://github.com/ArduPilot/ardupilot_gazebo.git "$ARDUPILOT_GAZEBO_DIR"
fi
cd "$ARDUPILOT_GAZEBO_DIR"
git fetch origin
git checkout "$ARDUPILOT_GAZEBO_REF"
mkdir -p build && cd build
GZ_VERSION=harmonic cmake .. -DCMAKE_BUILD_TYPE=RelWithDebInfo
make -j"$JOBS"

# --- Python packages for the control scripts ---------------------------------
log "Python packages for control/ scripts"
python3 -m pip install --user --upgrade pymavlink pyyaml

log "Done."
cat <<EOF

Installed:
  ArduPilot        : $ARDUPILOT_DIR  ($ARDUPILOT_REF)
  ardupilot_gazebo : $ARDUPILOT_GAZEBO_DIR

If you used non-default locations, export ARDUPILOT_DIR / ARDUPILOT_GAZEBO_DIR
in ~/.bashrc so scripts/env.sh picks them up.

Open a NEW shell (so ~/.profile changes apply), then:
  bash scripts/launch_fleet.sh
EOF
