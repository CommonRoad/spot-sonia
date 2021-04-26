# Make doc_doxygen optional if someone does not have / like doxygen
option(SPOT_BUILD_TARGET_DOC "Create \"make doc_doxygen\" target (requires Doxygen)" ON)

# Do nothing if nothing should be done
if (NOT SPOT_BUILD_TARGET_DOC)
    return()
endif ()

# Check if Doxygen is installed
find_package(Doxygen COMPONENTS dot OPTIONAL_COMPONENTS mscgen dia)
if (DOXYGEN_FOUND)
    # set input and output files
    set(DOXY_CONF_DIR doc)
    set(DOXYGEN_IN ${DOXY_CONF_DIR}/Doxyfile.in)
    set(DOXYGEN_OUT ${CMAKE_CURRENT_BINARY_DIR}/Doxyfile)
    set(DOXY_MAIN_PAGE README.md)

    # Request to configure the file
    configure_file(${DOXYGEN_IN} ${DOXYGEN_OUT} @ONLY)
    # Note the option ALL which allows to build the docs together with the application
    add_custom_target(
            doc_doxygen
            COMMAND ${DOXYGEN_EXECUTABLE} ${DOXYGEN_OUT}
            WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}
            COMMENT "Generating API documentation with Doxygen"
            VERBATIM
    )

    message(STATUS "Doxygen configured")
else ()
    message(
            WARNING
            "Doxygen needs to be installed to generate the doxygen documentation, you might also have to install dot (graphviz)"
    )
    set(SPOT_BUILD_TARGET_DOC OFF CACHE BOOL "" FORCE)
endif ()
