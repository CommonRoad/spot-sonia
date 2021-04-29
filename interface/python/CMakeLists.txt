message("Using variant Python")
file(GLOB_RECURSE python_files
        "*.h"
        "*.cpp"
        )
add_subdirectory(${PROJECT_SOURCE_DIR}/interface/python/pybind11)
pybind11_add_module(spot ${spot_files} ${python_files})
target_compile_features(spot PUBLIC cxx_std_17)
#set(PYBIND11_CPP_STANDARD -std=c++17) Does this even do anything?
