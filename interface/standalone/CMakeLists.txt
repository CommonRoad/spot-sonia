MESSAGE("Using variant STANDALONE")
# Exec
set(spot_exec spot_exec)
# Set the output folder where your program will be created
#set(CMAKE_BINARY_DIR ${CMAKE_SOURCE_DIR}/)
#set(EXECUTABLE_OUTPUT_PATH ${CMAKE_BINARY_DIR})

add_executable(${spot_exec} main.h main.cpp)
target_link_libraries(${spot_exec}
        PUBLIC
        ${spot_lib}
#        Boost::filesystem
#        Boost::program_options
#        OpenMP::OpenMP_CXX
        )
#target_link_libraries(${spot_exec} PUBLIC ${spot_lib})
target_compile_options(${spot_exec} PUBLIC -Werror)

# Use C++17
target_compile_features(${spot_lib} PUBLIC cxx_std_17)