option(SPOT_CODE_COVERAGE "Code Coverage" OFF)
if (SPOT_CODE_COVERAGE)

    # Check if tests are built
    if (NOT BUILD_TESTS)
        message(WARNING "Code Coverage only works with BUILD_TESTS=ON")
        set(BUILD_TESTS ON CACHE BOOL "${BUILD_TESTS_DESCRIPTION}" FORCE)
    endif ()

    # Check for Debug mode
    if (NOT CMAKE_BUILD_TYPE MATCHES Debug)
        message(WARNING "Code Coverage only works with CMAKE_BUILD_TYPE=Debug")
        set(CMAKE_BUILD_TYPE "Debug" CACHE STRING "${CMAKE_BUILD_DESCRIPTION}" FORCE)
    else ()
        message(STATUS "Spot code coverage enabled")

        target_compile_options(spot_test PRIVATE --coverage -fPIC -O0)
        target_link_options(spot_test PRIVATE --coverage -fPIC -O0)

        include(CodeCoverage)
        SETUP_TARGET_FOR_COVERAGE_gcovr_html(NAME spot_coverage
                EXECUTABLE spot_test
                DEPENDENCIES spot_test
                EXCLUDE "src/inputs/pugi_xml/pugixml.hpp"
                "src/inputs/pugi_xml/pugixml.cpp"
                "unitTests/*")
    endif ()
endif ()