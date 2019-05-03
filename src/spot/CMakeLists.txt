cmake_minimum_required(VERSION 2.8.12)
project(spot)

# Set to true for building python lib instead of executable
set(PYTHON True)

find_package(OpenMP)
if (OPENMP_FOUND)
    set (CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
    set (CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
    set (CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} ${OpenMP_EXE_LINKER_FLAGS}")
endif()

file(GLOB_RECURSE spot_files
    "src/world/*.h"
    "src/world/*.cpp"
    "src/geometry/*.h"
    "src/geometry/*.cpp"
    "src/prediction/*.h"
    "src/prediction/*.cpp"
    "src/unitTests/*.hpp"
    "src/unitTests/*.cpp"
    "src/output/commonroad/*.h"
    "src/output/commonroad/*.cpp"
    "src/inputs/pugi_xml/*.h"
    "src/inputs/pugi_xml/*.cpp"
    "src/auxiliaryDefs/*.h"
)

if (PYTHON)
    add_subdirectory(pybind11)
    pybind11_add_module(spot ${spot_files} src/main.h src/main.cpp pyext_src/pyModule.cpp)
else()
    # Set the output folder where your program will be created
    set(CMAKE_BINARY_DIR ${CMAKE_SOURCE_DIR}/)
    set(EXECUTABLE_OUTPUT_PATH ${CMAKE_BINARY_DIR})

    add_executable(spot_exec ${spot_files} src/main.h src/main.cpp)
endif()



