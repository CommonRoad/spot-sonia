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
#find_package(Boost REQUIRED COMPONENTS filesystem program_options)

# Create static library from spot files
file(GLOB_RECURSE spot_files
        "src/*.h"
        "src/*.cpp"
        )
#set(spot_files spot_files)
set(spot_lib spot_lib)
add_library(${spot_lib} STATIC ${spot_files})
#target_link_libraries(${spot_lib}
#        PUBLIC
#        Boost::filesystem
#        Boost::program_options
#        OpenMP::OpenMP_CXX
#        )

# Different build variants, Standalone is default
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
    find_package(Boost REQUIRED COMPONENTS filesystem program_options)
    target_link_libraries(${spot_lib}
            PUBLIC
            Boost::filesystem
            Boost::program_options
            OpenMP::OpenMP_CXX
            )

    # Tests
    add_subdirectory(unitTests)

    #Coverage
    if (CMAKE_COMPILER_IS_GNUCXX)
        include(CodeCoverageSpot)
    endif ()
elseif (VARIANT STREQUAL PYTHON)
    set(spot_python spot)
    message("Using variant Python")
    #    file(GLOB_RECURSE python_files
    #            "${PROJECT_SOURCE_DIR}/interface/python/*.h"
    #            "${PROJECT_SOURCE_DIR}/interface/python/*.cpp"
    #            )
    set(PYBIND11_CPP_STANDARD -std=c++17)
    add_subdirectory(${PROJECT_SOURCE_DIR}/interface/python/pybind11)
    pybind11_add_module(${spot_python} ${spot_files} interface/python/PythonInterface.h interface/python/PythonInterface.cpp
            interface/python/TranslatePythonTypes.h interface/python/TranslatePythonTypes.cpp)

    target_link_libraries(${spot_python}
            PUBLIC
            OpenMP::OpenMP_CXX
            )

    #pybind11_add_module(spot ${spot_files} ${python_files})
    #target_compile_features(spot PUBLIC cxx_std_17)
    #add_subdirectory(interface/python)
elseif (VARIANT STREQUAL ROS)
    add_subdirectory(interface/ros)
elseif (VARIANT STREQUAL ROSBMW)
    MESSAGE("Variant ROSBMW is not yet implemented.")
else ()
    MESSAGE("Invalid variant. Options are ${BUILD_VARIANTS}")
endif ()

#include(CodeCoverage)
#add_executable(spot_test_coverage unitTests/runners/test_exit_zero.cpp)
#target_link_libraries(spot_test_coverage PUBLIC ${spot_lib} spot_test)
##APPEND_COVERAGE_COMPILER_FLAGS()
#set(COVERAGE_GCOVR_EXCLUDES
#        src/inputs/pugi_xml/pugixml.hpp
#        src/inputs/pugi_xml/pugixml.cpp
#        unitTests/*
#        )

# Doxygen
include(Doxygen)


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

#else()
#    message("INVALID VARIANT")
#endif()
