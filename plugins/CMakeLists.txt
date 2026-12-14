cmake_minimum_required(VERSION 3.16)
project(nous_usv_plugins CXX)
set(CMAKE_CXX_STANDARD 17)

# Gazebo Harmonic (gz-sim 8). With ROS 2 Jazzy, source /opt/ros/jazzy first so
# the gz_*_vendor packages are found. Build: bash plugins/build.sh
find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(gz-transport13 REQUIRED)

add_library(PowerLimitedThruster SHARED PowerLimitedThruster.cc)
target_link_libraries(PowerLimitedThruster
  PRIVATE gz-sim8::gz-sim8 gz-plugin2::register gz-transport13::gz-transport13)

add_library(HullManoeuvring SHARED HullManoeuvring.cc)
target_link_libraries(HullManoeuvring
  PRIVATE gz-sim8::gz-sim8 gz-plugin2::register)
