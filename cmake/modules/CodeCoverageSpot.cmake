option(SPOT_CODE_COVERAGE "Code Coverage" OFF)
if (SPOT_CODE_COVERAGE)
    if (CMAKE_BUILD_TYPE MATCHES Debug)
        message(STATUS "Spot code coverage enabled")

        target_compile_options(spot_test PRIVATE --coverage -fPIC -O0)
        target_link_options(spot_test PRIVATE --coverage -fPIC -O0)

        include(CodeCoverage)
#        SETUP_TARGET_FOR_COVERAGE_GCOVR_HTML(NAME spot_coverage
        SETUP_TARGET_FOR_COVERAGE_gcovr_html(NAME spot_coverage
                EXECUTABLE spot_test
                DEPENDENCIES spot_test
                EXCLUDE "src/inputs/pugi_xml/pugixml.hpp"
                "src/inputs/pugi_xml/pugixml.cpp"
                "unitTests/*")

    else ()
        message(FATAL_ERROR "Code Coverage only works with CMAKE_BUILD_TYPE=Debug")
    endif ()
endif ()