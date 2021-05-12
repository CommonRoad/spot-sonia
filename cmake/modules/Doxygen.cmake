option(DOXYGEN "Doxygen documentation" OFF)

# Require dot, treat the other components as optional
if (DOXYGEN)
    find_package(Doxygen
            REQUIRED dot
            OPTIONAL_COMPONENTS mscgen dia)

    if (DOXYGEN_FOUND)
        set(spot_doc spot_doc)
        # Find all files
        file(GLOB_RECURSE ${spot_doc}
                "${PROJECT_SOURCE_DIR}/src/*.h"
                "${PROJECT_SOURCE_DIR}/src/*.cpp"
                )

        # Exclude pugixml stuff
        list(FILTER spot_doc EXCLUDE REGEX "pugi")

        set(DOXYGEN_INPUT_DIRECTORY ${spot_doc})
        set(DOXYGEN_OUTPUT_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/doxygen)
        set(DOXYGEN_INDEX_FILE ${DOXYGEN_OUTPUT_DIRECTORY}/xml/index.xml)
        set(DOXYGEN_GENERATE_HTML YES)
        set(DOXYGEN_GENERATE_XML NO)
        set(DOXYGEN_GENERATE_LATEX NO)

        doxygen_add_docs(doc_doxygen
                ${DOXYGEN_INPUT_DIRECTORY}
                COMMENT "Generating docs")
    else ()
        message(WARNING "Doxygen not found. No docs will be generated. Please install doxygen and dot.")
        set(DOXYGEN OFF CACHE BOOL "" FORCE)
    endif ()
endif ()