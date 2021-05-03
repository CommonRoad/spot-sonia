message("Using variant Python")
file(GLOB_RECURSE python_files
        "*.h"
        "*.cpp"
        )
add_subdirectory(${PROJECT_SOURCE_DIR}/interface/python/pybind11)
#pybind11_add_module(spot spot_lib python_files)
set(PYBIND11_CPP_STANDARD -std=c++17)
pybind11_add_module(spot ${spot_files} interface/python/PythonInterface.cpp interface/python/PythonInterface.h
        interface/python/TranslatePythonTypes.cpp interface/python/TranslatePythonTypes.h)
#target_compile_features(spot PUBLIC cxx_std_17)
