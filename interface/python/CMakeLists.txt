message("Using variant Python")
file(GLOB_RECURSE python_files
        "*.h"
        "*.cpp"
        )
add_subdirectory(interface/python/pybind11)
pybind11_add_module(spot ${spot_files} python_files)
set(PYBIND11_CPP_STANDARD -std=c++17)
