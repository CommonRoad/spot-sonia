MESSAGE("Using variant STANDALONE")
# Exec
set(spot_exec spot_exec)

# Boost
find_package(Boost REQUIRED COMPONENTS filesystem program_options)

add_executable(${spot_exec} main.h main.cpp)

# Link against spot shared library and Boost stuff
target_link_libraries(${spot_exec}
        PUBLIC
        ${spot_lib}
        Boost::filesystem
        Boost::program_options
        )

# Treat warnings as errors
target_compile_options(${spot_exec} PUBLIC -Werror)