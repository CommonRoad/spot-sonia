cmake_minimum_required(VERSION 3.15)

project(spot
        DESCRIPTION "Set-based prediction of traffic participants"
        LANGUAGES CXX)

# Module path
set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} "${CMAKE_SOURCE_DIR}/cmake/modules")

# Let ccmake and cmake-gui offer the default build type options
set(CMAKE_BUILD_TYPES "Debug;Release;RelWithDebInfo;MinSizeRel")
set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS ${CMAKE_BUILD_TYPES})

# Set Release as the default build type if it is not yet set
if (NOT CMAKE_BUILD_TYPE)
    set(
            CMAKE_BUILD_TYPE
            "Release"
            CACHE
            STRING "Choose the type of build, options are ${CMAKE_BUILD_TYPES}"
            FORCE
    )
endif ()

# We need OpenMP and Boost
find_package(OpenMP REQUIRED)
find_package(Boost 1.75 REQUIRED COMPONENTS filesystem program_options)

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

target_link_libraries(${spot_lib}
        PUBLIC
        Boost::filesystem
        Boost::program_options
        OpenMP::OpenMP_CXX
        )


# Different build variants, STANDALONE is default
set(BUILD_VARIANTS "STANDALONE;PYTHON;ROS;ROSBMW")
set(VARIANT
        "STANDALONE"
        CACHE STRING "Choose the build variant, options are (${BUILD_VARIANTS})."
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
add_subdirectory(interface/standalone)

# Distinguish between build variants
if (VARIANT STREQUAL STANDALONE)
    # Tests
    add_subdirectory(unitTests)

    #Coverage
    if (CMAKE_COMPILER_IS_GNUCXX)
        include(CodeCoverageSpot)
    endif ()
elseif (VARIANT STREQUAL PYTHON)
    add_subdirectory(interface/python)
elseif (VARIANT STREQUAL ROS)
    add_subdirectory(interface/ros)
elseif (VARIANT STREQUAL ROSBMW)
    message(STATUS "Variant ROSBMW is not yet implemented.")
else ()
    message(STATUS "Invalid variant. Options are ${BUILD_VARIANTS}")
endif ()

# Doxygen
include(Doxygen)

