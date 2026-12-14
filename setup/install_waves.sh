#!/usr/bin/env bash
# -----------------------------------------------------------------------------
# Optional: wave simulation (asv_wave_sim / gz-waves) for Gazebo Harmonic.
#   * FFT / trochoid / sinusoid wave fields (wind-driven ocean spectra)
#   * Hull-mesh hydrostatics + hydrodynamics on the moving wave surface
#
# Usage:  bash setup/install_waves.sh          (needs sudo for CGAL + FFTW)
# Then:   WAVES=1 bash scripts/launch_fleet.sh
# -----------------------------------------------------------------------------
set -eo pipefail

GZ_WS="${GZ_WS:-$HOME/gz_ws}"
ASV_WAVE_SIM_REF="${ASV_WAVE_SIM_REF:-master}"
ROS_SETUP="${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"

log() { printf '\n\033[1;36m==> %s\033[0m\n' "$*"; }

log "CGAL + FFTW (sudo)"
sudo apt-get update
sudo apt-get install -y libcgal-dev libfftw3-dev python3-colcon-common-extensions

mkdir -p "$GZ_WS/src"
if [ ! -d "$GZ_WS/src/asv_wave_sim/.git" ]; then
  log "Cloning asv_wave_sim"
  git clone https://github.com/srmainwaring/asv_wave_sim.git "$GZ_WS/src/asv_wave_sim"
fi
cd "$GZ_WS/src/asv_wave_sim"
git fetch origin
git checkout "$ASV_WAVE_SIM_REF"

log "Building gz-waves against Gazebo Harmonic"
# shellcheck disable=SC1090
[ -f "$ROS_SETUP" ] && { set +u; source "$ROS_SETUP"; }
export GZ_VERSION=harmonic
# ROS 2 Jazzy ships Ogre-Next in a vendor prefix pkg-config doesn't search
export PKG_CONFIG_PATH="/opt/ros/jazzy/opt/gz_ogre_next_vendor/lib/pkgconfig${PKG_CONFIG_PATH:+:$PKG_CONFIG_PATH}"
cd "$GZ_WS"
colcon build --merge-install --cmake-args \
  -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=OFF -DCMAKE_CXX_STANDARD=17

log "Building this project's plugins (power-limited thruster, hull manoeuvring)"
bash "$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/plugins/build.sh"

log "Done: $GZ_WS/install (scripts/env.sh picks it up automatically)"
