file(GLOB_RECURSE spot_tests
        "*.hpp"
        "*.cpp"
        )

# Tests
add_executable(spot_test ${spot_files} ${spot_tests})
target_link_libraries(spot_test PUBLIC ${spot_files_lib})

# Macro for test data directory
target_compile_definitions(
        spot_test PRIVATE
        UNITTESTDATA=\"${PROJECT_SOURCE_DIR}/unitTests/unittest_data/\"
)