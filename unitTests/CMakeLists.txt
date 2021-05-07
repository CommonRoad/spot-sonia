option(BUILD_TESTS ${BUILD_TESTS_DESCRIPTION} OFF)
if (BUILD_TESTS)
    message(STATUS "Spot tests enabled")
    file(GLOB_RECURSE spot_test_files
            "*.hpp"
            "*.cpp"
            )

    include(FetchContent)
    FetchContent_Declare(
            Catch2
            URL "${PROJECT_SOURCE_DIR}/libs/Catch2-2.x.zip"
    )
    FetchContent_MakeAvailable(Catch2)

    # Register with CTest
    include(CTest)
    include(Catch)
    include(ParseAndAddCatchTests)

    # New policy allows special characters in tests
    cmake_policy(SET CMP0110 NEW)

    set(spot_test ${PROJECT_NAME}_test)
    add_executable(${spot_test} ${spot_files} ${spot_test_files})
    target_link_libraries(${spot_test} PUBLIC ${spot_lib} Catch2::Catch2)
    ParseAndAddCatchTests(${spot_test})

    # Macro for test data directory
    target_compile_definitions(
            ${spot_test} PRIVATE
            UNITTESTDATA=\"${PROJECT_SOURCE_DIR}/unitTests/unittest_data/\"
    )
endif ()