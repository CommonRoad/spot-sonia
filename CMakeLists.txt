cmake_minimum_required(VERSION 3.5)

project(spot
        DESCRIPTION "Set-based prediction of traffic participants"
        LANGUAGES CXX)

# We need OpenMP and Boost
find_package(OpenMP REQUIRED)
find_package(Boost REQUIRED COMPONENTS filesystem program_options)

set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} "${CMAKE_SOURCE_DIR}/cmake/modules")

file(GLOB_RECURSE spot_files
        "src/*.h"
        "src/*.cpp"
        )

set(spot_files_lib spot_files_lib)
add_library(${spot_files_lib} STATIC ${spot_files})
target_link_libraries(${spot_files_lib}
        PUBLIC
        Boost::filesystem
        Boost::program_options
        OpenMP::OpenMP_CXX
        )

# Exec
add_executable(spot_exec interface/standalone/main.h interface/standalone/main.cpp)
target_link_libraries(spot_exec PUBLIC ${spot_files_lib})
target_compile_options(spot_exec PUBLIC -Werror)

add_subdirectory(unitTests)
#Coverage
#include(CodeCoverage)
#add_executable(spot_test_coverage unitTests/runners/test_exit_zero.cpp)
#target_link_libraries(spot_test_coverage PUBLIC ${spot_files_lib} spot_tests_lib)
##APPEND_COVERAGE_COMPILER_FLAGS()
#set(COVERAGE_GCOVR_EXCLUDES
#        src/inputs/pugi_xml/pugixml.hpp
#        src/inputs/pugi_xml/pugixml.cpp
#        unitTests/*
#        )

# Use C++17
target_compile_features(${spot_files_lib} PUBLIC cxx_std_17)

#Doxygen
include(doxygen)

# Let ccmake and cmake-gui offer the default build type options
set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS "Debug;Release;RelWithDebInfo;MinSizeRel")

# Set Release as the default build type if it is not yet set
if (NOT CMAKE_BUILD_TYPE)
    set(
            CMAKE_BUILD_TYPE
            "Release"
            CACHE
            STRING "Choose the type of build, options are: Debug Release RelWithDebInfo MinSizeRel."
            FORCE
    )
endif (NOT CMAKE_BUILD_TYPE)


# Set a default build type if none was specified
#set(default_build_type "Release")
#if(EXISTS "${CMAKE_SOURCE_DIR}/.git")
#  set(default_build_type "Debug")
#endif()
#
#if(NOT CMAKE_BUILD_TYPE)
#  message(STATUS "Setting build type to '${default_build_type}' as none was specified.")
#  set(CMAKE_BUILD_TYPE "${default_build_type}" CACHE
#      STRING "Choose the type of build." FORCE)
#endif()
#
##Setting the configuration type
##-fomit-frame-pointer -> no good profiling possible
## Remove -march=native to be able to test for other architectures (not hardcoded!)
#add_compile_options("-std=c++17" "-march=native" "-fomit-frame-pointer")
#add_compile_options(
#    "$<$<CONFIG:RELEASE>:-O3>"
#    "$<$<CONFIG:DEBUG>:-DDEBUG;-Wall;-ggdb;-Werror;-Wignored-qualifiers;-O0;-g3>"
#)
#if (CMAKE_BUILD_TYPE MATCHES "Release")
#    message("Build configuration = RELEASE")
#elseif (CMAKE_BUILD_TYPE MATCHES "Debug")
#    add_definitions(-DDEBUG_CONFIG=true)
#    message("Build configuration = DEBUG")
#else()
#    message("ERROR: Parameter for the build configuration must be provided."
#	    "\nOptions:"
#	    "\ncmake -DCMAKE_BUILD_TYPE=Release ."
#	    "\ncmake -DCMAKE_BUILD_TYPE=Debug .")
#    return()
#endif ()
#
#
##find_package(OpenMP)
##if (OPENMP_FOUND)
##    set (CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
##    set (CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
##    set (CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} ${OpenMP_EXE_LINKER_FLAGS}")
##endif()
#
#target_compile_options(spot_exec PRIVATE -Werror)
#
####
#
#set(VARIANT "STANDALONE" CACHE STRING "Variant to build. Can be one of STANDALONE, ROS, ROSBMW (not yet implemented), PYTHON")
#if (VARIANT STREQUAL STANDALONE)
#    message("USING VARIANT STANDALONE")
#    file(GLOB_RECURSE spot_tests
#        "unitTests/*.hpp"
#        "unitTests/suites/*.cpp"
#    )
#
#	find_package(Boost REQUIRED COMPONENTS filesystem program_options)
#	include_directories( ${Boost_INCLUDE_DIRS} )
#    # Set the output folder where your program will be created
#    set(CMAKE_BINARY_DIR ${CMAKE_SOURCE_DIR}/)
#    set(EXECUTABLE_OUTPUT_PATH ${CMAKE_BINARY_DIR})
#
#    add_executable(spot_exec ${spot_files} interface/standalone/main.h interface/standalone/main.cpp)
#    add_executable(spot_test ${spot_files} ${spot_tests} unitTests/runners/test.cpp)
#	target_link_libraries (spot_exec Boost::filesystem Boost::program_options)
#
#
#    if(CMAKE_COMPILER_IS_GNUCXX)
#        # set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fprofile-arcs -ftest-coverage -fPIC -O0")
#        add_executable(spot_test_coverage ${spot_files} ${spot_tests} unitTests/runners/test_exit_zero.cpp)
#        target_compile_options(spot_test_coverage PRIVATE -fprofile-arcs -ftest-coverage -fPIC -O0)
#        target_link_options(spot_test_coverage PRIVATE -fprofile-arcs -ftest-coverage -fPIC -O0)
#
#        set(COVERAGE_GCOVR_EXCLUDES
#                src/inputs/pugi_xml/pugixml.hpp
#                src/inputs/pugi_xml/pugixml.cpp
#                unitTests/*
#        )
#
#        include(CodeCoverage)
#        SETUP_TARGET_FOR_COVERAGE_GCOVR_HTML(NAME spot_coverage
#                EXECUTABLE spot_test_coverage
#                DEPENDENCIES spot_test_coverage)
#    endif()
#elseif (VARIANT STREQUAL PYTHON)
#    message("USING VARIANT PYTHON")
#TODO glob
#    add_subdirectory(interface/python/pybind11)
#    set(PYBIND11_CPP_STANDARD -std=c++17)
#    pybind11_add_module(spot ${spot_files} interface/python/PythonInterface.cpp interface/python/PythonInterface.h
#            interface/python/TranslatePythonTypes.cpp interface/python/TranslatePythonTypes.h)
#elseif (VARIANT STREQUAL ROS)
#    message("USING VARIANT ROS")
#    ## Find catkin macros and libraries
#    ## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
#    ## is used, also find other catkin packages
#    find_package(catkin REQUIRED COMPONENTS
#        roscpp
#        rospy
#        std_msgs
#        visualization_msgs
#        dynamic_reconfigure
#        actionlib
#        message_generation
#        tf
#    )
#
#    file(GLOB_RECURSE ros_files
#        "interface/ros/rviz/*.h"
#        "interface/ros/rviz/*.cpp"
#        "interface/ros/ros.h"
#        "interface/ros/ros.cpp"
#    )
#
#    ## System dependencies are found with CMake's conventions
#    #find_package(Boost REQUIRED COMPONENTS system)
#
#    ################################################
#    ## Declare ROS dynamic reconfigure parameters ##
#    ################################################
#
#    ## To declare and build dynamic reconfigure parameters within this
#    ## package, follow these steps:
#    ## * In the file package.xml:
#    ##   * add a build_depend and a exec_depend tag for "dynamic_reconfigure"
#    ## * In this file (CMakeLists.txt):
#    ##   * add "dynamic_reconfigure" to
#    ##     find_package(catkin REQUIRED COMPONENTS ...)
#    ##   * uncomment the "generate_dynamic_reconfigure_options" section below
#    ##     and list every .cfg file to be processed
#
#    ## Generate dynamic reconfigure parameters in the 'cfg' folder
#    generate_dynamic_reconfigure_options(
#            interface/ros/cfg/Tutorials.cfg
#    )
#
#    ###################################
#    ## catkin specific configuration ##
#    ###################################
#    ## The catkin_package macro generates cmake Config files for your package
#    ## Declare things to be passed to dependent projects
#    ## INCLUDE_DIRS: uncomment this if your package contains header files
#    ## LIBRARIES: libraries you create in this project that dependent projects also need
#    ## CATKIN_DEPENDS: catkin_packages dependent projects also need
#    ## DEPENDS: system dependencies of this project that dependent projects also need
#    catkin_package(
#            #  INCLUDE_DIRS include
#            #  LIBRARIES beginner_tutorials
#            #  CATKIN_DEPENDS roscpp rospy std_msgs
#            #  DEPENDS system_lib
#    )
#
#    ###########
#    ## Build ##
#    ###########
#
#    ## Specify additional locations of header files
#    ## Your package locations should be listed before other locations
#    include_directories(
#            # include
#            ${catkin_INCLUDE_DIRS}
#    )
#
#    add_executable(spot ${spot_files} ${ros_files})
#    add_dependencies(spot set_based_prediction_gencfg ${catkin_EXPORTED_TARGETS})
#    target_link_libraries(spot ${catkin_LIBRARIES} ${Boost_LIBRARIES})
#else()
#    message("INVALID VARIANT")
#endif()
