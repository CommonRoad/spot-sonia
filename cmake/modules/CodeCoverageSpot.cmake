option(SPOT_CODE_COVERAGE "Code Coverage" OFF)
if (SPOT_CODE_COVERAGE)
    if (CMAKE_BUILD_TYPE MATCHES Debug)
        message(STATUS "Spot code coverage enabled")
        include(CodeCoverage)
        #append_coverage_compiler_flags(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_COVERAGE} ${CMAKE_CXX_FLAGS_DEBUG}")
        append_coverage_compiler_flags()
        set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} --coverage -g -O0")
        setup_target_for_coverage_gcovr_html(NAME ${PROJECT_NAME}_coverage
                EXECUTABLE ${PROJECT_NAME}_test
                BASE_DIRECTORY "coverageReport/"
                DEPENDENCIES ${PROJECT_NAME}_coverage
                EXCLUDE     "src/inputs/pugi_xml/pugixml.hpp"
                            "src/inputs/pugi_xml/pugixml.cpp"
                            "unitTests/*")

    else ()
        message(FATAL_ERROR "Code Coverage only works with CMAKE_BUILD_TYPE = Debug")
    endif ()
endif ()