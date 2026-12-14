#!/usr/bin/env bash
# Build this project's Gazebo plugins into plugins/build (scripts/env.sh adds it).
set -eo pipefail
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
[ -f /opt/ros/jazzy/setup.bash ] && { set +u; source /opt/ros/jazzy/setup.bash; }
cmake -S "$DIR" -B "$DIR/build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$DIR/build" -j"$(nproc)"
