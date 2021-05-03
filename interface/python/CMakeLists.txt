message("Using variant PYTHON")

set(spot_python spot)
set(PYBIND11_CPP_STANDARD -std=c++17)
add_subdirectory(pybind11)
pybind11_add_module(${spot_python} PythonInterface.h PythonInterface.cpp
        TranslatePythonTypes.h TranslatePythonTypes.cpp)

target_link_libraries(${spot_python}
        PUBLIC
        spot_lib
#        Boost::filesystem
#        Boost::program_options
#        OpenMP::OpenMP_CXX
        )
