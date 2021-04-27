file(GLOB_RECURSE spot_tests
        "*.hpp"
        "*.cpp"
        )

Include(FetchContent)
FetchContent_Declare(
        Catch2
        URL "${PROJECT_SOURCE_DIR}/libs/Catch2-2.x.zip"
)

FetchContent_MakeAvailable(Catch2)
include(CTest)
include(Catch)
include(ParseAndAddCatchTests)
set(spot_test spot_test)
add_executable(${spot_test} ${spot_files} ${spot_tests})
target_link_libraries(${spot_test} PUBLIC ${spot_lib} Catch2::Catch2)
ParseAndAddCatchTests(${spot_test})

# Macro for test data directory
target_compile_definitions(
        ${spot_test} PRIVATE
        UNITTESTDATA=\"${PROJECT_SOURCE_DIR}/unitTests/unittest_data/\"
)