option(DOXYGEN "Doxygen documentation" OFF)

# Require dot, treat the other components as optional
if (DOXYGEN)
    find_package(Doxygen
            REQUIRED dot
            OPTIONAL_COMPONENTS mscgen dia)

    if (DOXYGEN_FOUND)
        # Find all the public headers
        file(GLOB_RECURSE spot_headers
                "${PROJECT_SOURCE_DIR}/src/*.h"
                "${PROJECT_SOURCE_DIR}/src/*.cpp"
                )

        # Exclude pugixml stuff
        list(FILTER spot_headers EXCLUDE REGEX "pugi")

        set(DOXYGEN_INPUT_DIRECTORY ${spot_headers})
        set(DOXYGEN_OUTPUT_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/doxygen)
        set(DOXYGEN_INDEX_FILE ${DOXYGEN_OUTPUT_DIRECTORY}/xml/index.xml)
        set(DOXYGEN_GENERATE_HTML YES)
        set(DOXYGEN_GENERATE_XML YES)

        doxygen_add_docs(Doxygen
                ${DOXYGEN_INPUT_DIRECTORY}
                COMMENT "Generating docs")
    endif ()
endif ()