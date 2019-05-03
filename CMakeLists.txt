cmake_minimum_required(VERSION 2.8.3)
project(set_based_prediction)

## Compile as C++11, supported in ROS Kinetic and newer
#SET(CMAKE_C_COMPILER /usr/bin/clang-6.0)
#SET(CMAKE_CXX_COMPILER /usr/bin/clang++-6.0)
add_compile_options(-std=c++17 -march=native -fomit-frame-pointer -O3)

find_package(OpenMP)
if (OPENMP_FOUND)
    set (CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
    set (CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
    set (CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} ${OpenMP_EXE_LINKER_FLAGS} -lboost_system")
endif()

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  visualization_msgs
  dynamic_reconfigure
  actionlib
  message_generation
  tf
)

## System dependencies are found with CMake's conventions
#find_package(Boost REQUIRED COMPONENTS system)

################################################
## Declare ROS dynamic reconfigure parameters ##
################################################

## To declare and build dynamic reconfigure parameters within this
## package, follow these steps:
## * In the file package.xml:
##   * add a build_depend and a exec_depend tag for "dynamic_reconfigure"
## * In this file (CMakeLists.txt):
##   * add "dynamic_reconfigure" to
##     find_package(catkin REQUIRED COMPONENTS ...)
##   * uncomment the "generate_dynamic_reconfigure_options" section below
##     and list every .cfg file to be processed

## Generate dynamic reconfigure parameters in the 'cfg' folder
generate_dynamic_reconfigure_options(
  cfg/Tutorials.cfg
  #...
)

###################################
## catkin specific configuration ##
###################################
## The catkin_package macro generates cmake config files for your package
## Declare things to be passed to dependent projects
## INCLUDE_DIRS: uncomment this if your package contains header files
## LIBRARIES: libraries you create in this project that dependent projects also need
## CATKIN_DEPENDS: catkin_packages dependent projects also need
## DEPENDS: system dependencies of this project that dependent projects also need
catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES beginner_tutorials
#  CATKIN_DEPENDS roscpp rospy std_msgs
#  DEPENDS system_lib
)

###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
# include
  ${catkin_INCLUDE_DIRS}
)

file(GLOB_RECURSE spot_files
    "src/spot/src/inputs/pugi_xml/*.h"
    "src/spot/src/inputs/pugi_xml/*.cpp"
    "src/spot/src/world/*.h"
    "src/spot/src/world/*.cpp"
    "src/spot/src/main.h"
    "src/spot/src/main.cpp"
    "src/spot/src/geometry/*.h"
    "src/spot/src/geometry/*.cpp"
    "src/spot/src/prediction/*.h"
    "src/spot/src/prediction/*.cpp"
    "src/spot/src/unitTests/*.hpp"
    "src/spot/src/unitTests/*.cpp"
    "src/spot/src/output/*.h"
    "src/spot/src/output/*.cpp"
    "src/spot/src/inputs/pugi_xml/*.h"
    "src/spot/src/inputs/pugi_xml/*.cpp"
    "src/spot/src/auxiliaryDefs/*.h"
)

add_executable(spot ${spot_files})
add_dependencies(spot set_based_prediction_gencfg ${catkin_EXPORTED_TARGETS})
target_link_libraries(spot ${catkin_LIBRARIES} ${Boost_LIBRARIES})



