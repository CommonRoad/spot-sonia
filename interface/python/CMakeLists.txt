message("Using variant PYTHON")
set(spot_python commonroad_spot)

# Pybind
add_subdirectory(pybind11)
pybind11_add_module(${spot_python} ${spot_files} PythonInterface.h PythonInterface.cpp
        TranslatePythonTypes.h TranslatePythonTypes.cpp)

# Link against OpenMP
target_link_libraries(${spot_python}
        PUBLIC
        OpenMP::OpenMP_CXX
        )
# Use C++17
target_compile_features(${spot_python} PUBLIC cxx_std_17)
target_compile_definitions(
        ${spot_python} PUBLIC
        RESULTS=\"${PROJECT_SOURCE_DIR}/results/\"
)
