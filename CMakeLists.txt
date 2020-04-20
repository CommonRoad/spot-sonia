cmake_minimum_required(VERSION 2.8.12)
project(spot)
set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} "${CMAKE_SOURCE_DIR}/cmake/")
set(CMAKE_CXX_STANDARD 17)

# Set a default build type if none was specified
set(default_build_type "Release")
if(EXISTS "${CMAKE_SOURCE_DIR}/.git")
  set(default_build_type "Debug")
endif()

if(NOT CMAKE_BUILD_TYPE)
  message(STATUS "Setting build type to '${default_build_type}' as none was specified.")
  set(CMAKE_BUILD_TYPE "${default_build_type}" CACHE
      STRING "Choose the type of build." FORCE)
endif()

#Setting the configuration type
add_compile_options("-std=c++17" "-march=native" "-fomit-frame-pointer")
add_compile_options(
    "$<$<CONFIG:RELEASE>:-O3>"
    "$<$<CONFIG:DEBUG>:-DDEBUG;-Wall;-ggdb;-Werror;-Wignored-qualifiers;-O0;-g3>"
)
if (CMAKE_BUILD_TYPE MATCHES "Release")
    message("Build configuration = RELEASE")
elseif (CMAKE_BUILD_TYPE MATCHES "Debug")
    add_definitions(-DDEBUG_CONFIG=true)
    message("Build configuration = DEBUG")
else()
    message("ERROR: Parameter for the build configuration must be provided."
	    "\nOptions:"
	    "\ncmake -DCMAKE_BUILD_TYPE=Release ."
	    "\ncmake -DCMAKE_BUILD_TYPE=Debug .")
    return()
endif ()

find_package(OpenMP)
if (OPENMP_FOUND)
    set (CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
    set (CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
    set (CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} ${OpenMP_EXE_LINKER_FLAGS}")
endif()

file(GLOB_RECURSE spot_files
    "src/world/*.h"
    "src/world/*.cpp"
    "src/world/lane/*.cpp"
    "src/world/lane/*.h"
    "src/world/lanelets/*.h"
    "src/world/lanelets/*.cpp"
	"src/world/track/*.h"
	"src/world/track/*.cpp"
	"src/world/track/*.ipp"
	"src/world/obstacle/*.cpp"
	"src/world/obstacle/*.h"
	"src/world/obstacle/*.ipp"
    "src/geometry/*.h"
    "src/geometry/*.cpp"
    "src/prediction/*.h"
    "src/prediction/*.cpp"
    "src/inputs/pugi_xml/*.h"
    "src/inputs/pugi_xml/*.cpp"
    "src/inputs/XMLReader.h"
    "src/inputs/XMLReader.cpp"
    "src/auxiliaryDefs/*.h"
	"src/auxiliaryDefs/*.cpp"
)

set(VARIANT "STANDALONE" CACHE STRING "Variant to build. Can be one of STANDALONE, ROS, ROSBMW (not yet implemented), PYTHON")
if (VARIANT STREQUAL STANDALONE)
    message("USING VARIANT STANDALONE")
    file(GLOB_RECURSE spot_tests
        "src/unitTests/*.hpp"
        "src/unitTests/suites/*.cpp"
    )

    cmake_minimum_required(VERSION 3.5)
	find_package(Boost REQUIRED COMPONENTS filesystem program_options)
	include_directories( ${Boost_INCLUDE_DIRS} )
    # Set the output folder where your program will be created
    set(CMAKE_BINARY_DIR ${CMAKE_SOURCE_DIR}/)
    set(EXECUTABLE_OUTPUT_PATH ${CMAKE_BINARY_DIR})

    add_executable(spot_exec ${spot_files} interface/standalone/main.h interface/standalone/main.cpp)
    add_executable(spot_test ${spot_files} ${spot_tests} src/unitTests/runners/test.cpp)
	target_link_libraries (spot_exec Boost::filesystem Boost::program_options)

    if(CMAKE_COMPILER_IS_GNUCXX)
        # set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fprofile-arcs -ftest-coverage -fPIC -O0")
        add_executable(spot_test_coverage ${spot_files} ${spot_tests} src/unitTests/runners/test_exit_zero.cpp)
        target_compile_options(spot_test_coverage PRIVATE -fprofile-arcs -ftest-coverage -fPIC -O0)
        target_link_options(spot_test_coverage PRIVATE -fprofile-arcs -ftest-coverage -fPIC -O0)

        set(COVERAGE_GCOVR_EXCLUDES
                src/inputs/pugi_xml/pugixml.hpp
                src/inputs/pugi_xml/pugixml.cpp
                src/unitTests/*
        )
        
        include(CodeCoverage)
        SETUP_TARGET_FOR_COVERAGE_GCOVR_HTML(NAME spot_coverage
                EXECUTABLE spot_test_coverage
                DEPENDENCIES spot_test_coverage)
    endif()
elseif (VARIANT STREQUAL PYTHON)
    message("USING VARIANT PYTHON")
    add_subdirectory(interface/python/pybind11)
    set(PYBIND11_CPP_STANDARD -std=c++17)
    pybind11_add_module(spot ${spot_files} interface/python/PythonInterface.cpp interface/python/PythonInterface.h
            interface/python/TranslatePythonTypes.cpp interface/python/TranslatePythonTypes.h)
elseif (VARIANT STREQUAL ROS)
    message("USING VARIANT ROS")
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

    file(GLOB_RECURSE ros_files
        "interface/ros/rviz/*.h"
        "interface/ros/rviz/*.cpp"
        "interface/ros/ros.h"
        "interface/ros/ros.cpp"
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
            interface/ros/cfg/Tutorials.cfg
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

    add_executable(spot ${spot_files} ${ros_files})
    add_dependencies(spot set_based_prediction_gencfg ${catkin_EXPORTED_TARGETS})
    target_link_libraries(spot ${catkin_LIBRARIES} ${Boost_LIBRARIES})
else()
    message("INVALID VARIANT")
endif()
