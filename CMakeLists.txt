cmake_minimum_required(VERSION 2.8.12)
project(spot)
set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} "${CMAKE_SOURCE_DIR}/cmake/")

# Set to true for building python lib instead of executable
set(PYTHON False)
add_compile_options(-std=c++17 -march=native -fomit-frame-pointer -O3)
find_package(OpenMP)
if (OPENMP_FOUND)
    set (CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
    set (CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
    set (CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} ${OpenMP_EXE_LINKER_FLAGS}")
endif()

file(GLOB_RECURSE spot_tests
    "src/unitTests/*.hpp"
    "src/unitTests/suites/*.cpp"
)

file(GLOB_RECURSE spot_files
    "src/world/*.h"
    "src/world/*.cpp"
    "src/geometry/*.h"
    "src/geometry/*.cpp"
    "src/prediction/*.h"
    "src/prediction/*.cpp"
    "src/output/commonroad/*.h"
    "src/output/commonroad/*.cpp"
    "src/inputs/pugi_xml/*.h"
    "src/inputs/pugi_xml/*.cpp"
    "src/auxiliaryDefs/*.h"
    "src/inputs/XMLReader.cpp"
    "src/inputs/XMLReader.h"
)

if (PYTHON)
    add_subdirectory(interface/python/pybind11)
    set(PYBIND11_CPP_STANDARD -std=c++17)
    pybind11_add_module(spot ${spot_files} interface/python/PythonInterface.cpp interface/python/PythonInterface.h)

else()
    # Set the output folder where your program will be created
    set(CMAKE_BINARY_DIR ${CMAKE_SOURCE_DIR}/)
    set(EXECUTABLE_OUTPUT_PATH ${CMAKE_BINARY_DIR})

    add_executable(spot_exec ${spot_files} interface/standalone/main.cpp interface/standalone/main.h)
    add_executable(spot_test ${spot_files} ${spot_tests} src/unitTests/runners/test.cpp)


    if(CMAKE_COMPILER_IS_GNUCXX)
        # set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fprofile-arcs -ftest-coverage -fPIC -O0")
        add_executable(spot_test_coverage ${spot_files} ${spot_tests} src/unitTests/runners/test_exit_zero.cpp)
        target_compile_options(spot_test_coverage PRIVATE -fprofile-arcs -ftest-coverage -fPIC -O0)
        target_link_options(spot_test_coverage PRIVATE -fprofile-arcs -ftest-coverage -fPIC -O0)

        include(CodeCoverage)
        SETUP_TARGET_FOR_COVERAGE_GCOVR_HTML(NAME spot_coverage
                EXECUTABLE spot_test_coverage
                DEPENDENCIES spot_test_coverage)
    endif()
endif()
