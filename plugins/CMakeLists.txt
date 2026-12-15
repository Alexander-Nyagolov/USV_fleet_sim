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

# Optional gz-waves (setup/install_waves.sh, ~/gz_ws/install): lets the
# thruster sample the wave surface for propeller ventilation.
# (Linked by file: the gz-waves1 CMake target names CGAL_Core / CGAL as
# libraries, but CGAL 5 is header-only, so the link fails.)
find_library(GZ_WAVES_LIB gz-waves1)
find_path(GZ_WAVES_INC gz/waves/Wavefield.hh PATH_SUFFIXES include/gz/waves1)
find_package(Eigen3 QUIET)
if(GZ_WAVES_LIB AND GZ_WAVES_INC AND Eigen3_FOUND)
  target_include_directories(PowerLimitedThruster PRIVATE ${GZ_WAVES_INC})
  target_link_libraries(PowerLimitedThruster PRIVATE ${GZ_WAVES_LIB} Eigen3::Eigen)
  target_compile_definitions(PowerLimitedThruster PRIVATE NOUS_HAVE_GZ_WAVES)
  message(STATUS "PowerLimitedThruster: gz-waves found, ventilation uses the wave surface")
else()
  message(STATUS "PowerLimitedThruster: no gz-waves, ventilation uses the plane z = 0")
endif()

add_library(HullManoeuvring SHARED HullManoeuvring.cc)
target_link_libraries(HullManoeuvring
  PRIVATE gz-sim8::gz-sim8 gz-plugin2::register)
