message("Using variant PYTHON")

set(spot_python spot)
add_subdirectory(pybind11)
#set(PYBIND11_CPP_STANDARD -std=c++17)
#set(CMAKE_CXX_STANDARD=17)
pybind11_add_module(${spot_python} PythonInterface.h PythonInterface.cpp
        TranslatePythonTypes.h TranslatePythonTypes.cpp)

target_link_libraries(${spot_python}
        PUBLIC
        spot_lib
        )
