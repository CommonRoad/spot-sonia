MESSAGE("Using variant STANDALONE")
# Exec
set(spot_exec spot_exec)

# Boost
find_package(Boost REQUIRED COMPONENTS filesystem program_options)

add_executable(${spot_exec} main.h main.cpp)
target_link_libraries(${spot_exec}
        PUBLIC
        ${spot_lib}
        Boost::filesystem
        Boost::program_options
        )

target_compile_options(${spot_exec} PUBLIC -Werror)

## Use C++17
#target_compile_features(${spot_lib} PUBLIC cxx_std_17)