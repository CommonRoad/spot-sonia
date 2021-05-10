cmake_minimum_required(VERSION 3.15)

project(spot
        DESCRIPTION "Set-based prediction of traffic participants"
        LANGUAGES CXX)

# Module path
set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} "${CMAKE_CURRENT_SOURCE_DIR}/cmake/modules")

# Let ccmake and cmake-gui offer the default build type options
set(CMAKE_BUILD_TYPES "Debug;Release;RelWithDebInfo;MinSizeRel")
set(CMAKE_BUILD_DESCRIPTION "Choose the type of build, options are ${CMAKE_BUILD_TYPES}")
set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS ${CMAKE_BUILD_TYPES})

# Set Release as the default build type if it is not yet set
if (NOT CMAKE_BUILD_TYPE)
    set(
            CMAKE_BUILD_TYPE
            "Release"
            CACHE
            STRING "${CMAKE_BUILD_DESCRIPTION}"
            FORCE
    )
endif ()

# We need OpenMP
find_package(OpenMP REQUIRED)

message(STATUS "MODULE PATH: ${CMAKE_MODULE_PATH}")
# Doxygen
include(Doxygen)

# Create shared library from spot files
file(GLOB_RECURSE spot_files
        "src/*.h"
        "src/*.cpp"
        )

set(spot_lib spot_lib)
add_library(${spot_lib} SHARED ${spot_files})

# Macro for results folder
# TODO Might make more sense as an argument to be passed by user
target_compile_definitions(
        spot_lib PUBLIC
        RESULTS=\"${PROJECT_SOURCE_DIR}/results/\"
)

# Link against OpenMP
target_link_libraries(${spot_lib}
        PUBLIC
        OpenMP::OpenMP_CXX
        )

# Use C++17
target_compile_features(${spot_lib} PUBLIC cxx_std_17)

# Different build variants, STANDALONE is default
set(BUILD_VARIANTS "STANDALONE;PYTHON;ROS;ROSBMW")
set(VARIANT
        "STANDALONE"
        CACHE STRING "Choose the build variant, options are ${BUILD_VARIANTS}."
        )

set_property(CACHE VARIANT PROPERTY STRINGS ${BUILD_VARIANTS})

if (NOT VARIANT)
    set(
            VARIANT
            "STANDALONE"
            CACHE
            STRING "Choose the build variant, options are ${BUILD_VARIANTS}"
            FORCE
    )
endif ()

# Distinguish between build variants
if (VARIANT STREQUAL STANDALONE)
    add_subdirectory(interface/standalone)
    # Tests
    set(BUILD_TESTS_DESCRIPTION "Enable unit testing with catch2 and ctest")
    add_subdirectory(unitTests)

    #Coverage
    if (CMAKE_COMPILER_IS_GNUCXX)
        include(CodeCoverageSpot)
    endif ()
elseif (VARIANT STREQUAL PYTHON)
    add_subdirectory(interface/python)
elseif (VARIANT STREQUAL ROS)
    add_subdirectory(interface/ros)
    #    message("Using variant ROS")

    #    ## Find catkin macros and libraries
    #    ## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
    #    ## is used, also find other catkin packages
    #    find_package(catkin REQUIRED COMPONENTS
    #            roscpp
    #            rospy
    #            std_msgs
    #            visualization_msgs
    #            dynamic_reconfigure
    #            actionlib
    #            message_generation
    #            tf
    #            )

    #    file(GLOB_RECURSE ros_files
    #            "interface/ros/*.h"
    #            "interface/ros/*.cpp"
    #            )

    #    ################################################
    #    ## Declare ROS dynamic reconfigure parameters ##
    #    ################################################

    #    ## To declare and build dynamic reconfigure parameters within this
    #    ## package, follow these steps:
    #    ## * In the file package.xml:
    #    ##   * add a build_depend and a exec_depend tag for "dynamic_reconfigure"
    #    ## * In this file (CMakeLists.txt):
    #    ##   * add "dynamic_reconfigure" to
    #    ##     find_package(catkin REQUIRED COMPONENTS ...)
    #    ##   * uncomment the "generate_dynamic_reconfigure_options" section below
    #    ##     and list every .cfg file to be processed

    #    ## Generate dynamic reconfigure parameters in the 'cfg' folder
    #    generate_dynamic_reconfigure_options(
    #            interface/ros/cfg/Tutorials.cfg
    #    )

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

    #    ###########
    #    ## Build ##
    #    ###########

    #    ## Specify additional locations of header files
    #    ## Your package locations should be listed before other locations
    #    include_directories(
    #            # include
    #            ${catkin_INCLUDE_DIRS}
    #    )
    #    #message("Files: ${ros_files}")
    #    add_executable(spot ${ros_files})
    #    #    add_executable(spot ${spot_files} ${ros_files})

    #    add_dependencies(spot ${PROJECT_NAME}_gencfg ${catkin_EXPORTED_TARGETS})
    #    target_link_libraries(spot ${spot_lib} ${catkin_LIBRARIES} ${Boost_LIBRARIES})

elseif (VARIANT STREQUAL ROSBMW)
    message(STATUS "Variant ROSBMW is not yet implemented.")
else ()
    message(STATUS "Invalid variant. Options are ${BUILD_VARIANTS}")
endif ()



