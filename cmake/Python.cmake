include(FetchContent)

find_package(Python REQUIRED COMPONENTS Interpreter Development.Module)
set(PYBIND11_FINDPYTHON ON)
set(PYBIND11_INSTALL OFF CACHE BOOL "" FORCE)
set(PYBIND11_TEST OFF CACHE BOOL "" FORCE)

FetchContent_Declare(
        pybind11
        GIT_REPOSITORY https://github.com/pybind/pybind11.git
        GIT_TAG v3.1.0
        GIT_SHALLOW TRUE
        FIND_PACKAGE_ARGS 3.1 CONFIG
)

FetchContent_MakeAvailable(pybind11)

pybind11_add_module(fil
        python/src/bindings.cpp
        python/src/bindings_core.cpp
        python/src/bindings_physics.cpp
        python/src/bindings_engine.cpp
        python/src/bindings_io.cpp
)
target_link_libraries(fil PRIVATE Tissu::Core)
tissu_enable_warnings(fil)

if (TISSU_BUILD_VIEWER)
    target_sources(fil PRIVATE python/src/bindings_viewer.cpp)
    target_link_libraries(fil PRIVATE ViewerCore)
    target_compile_definitions(fil PRIVATE TISSU_HAS_VIEWER)
endif ()

set_target_properties(fil PROPERTIES
        LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
)

set(STUB_DIR "${CMAKE_CURRENT_BINARY_DIR}/stubs/$<CONFIG>")
set(STUB_OUTPUT "${STUB_DIR}/fil.pyi")
# Call the stubgen entry point with the same interpreter used to build the module.
add_custom_command(
        TARGET fil POST_BUILD
        BYPRODUCTS "${STUB_OUTPUT}"
        COMMAND ${CMAKE_COMMAND} -E rm -f "${STUB_OUTPUT}"
        COMMAND ${CMAKE_COMMAND} -E env
        "PYTHONPATH=$<TARGET_FILE_DIR:fil>"
        "${Python_EXECUTABLE}" -c "import fil; from mypy.stubgen import main; main()"
        -m fil --output "${STUB_DIR}"
        COMMAND "${Python_EXECUTABLE}" -c
        "import sys; from pathlib import Path; sys.exit(None if Path(sys.argv[1]).is_file() else 'stubgen did not generate fil.pyi')"
        "${STUB_OUTPUT}"
        COMMENT "Generating Python stubs for fil"
        VERBATIM
)

if (TISSU_COPY_PYTHON_ARTIFACTS)
    add_custom_target(tissu_python_artifacts ALL
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "$<TARGET_FILE:fil>" "${STUB_OUTPUT}" "${PROJECT_SOURCE_DIR}/python/tissu"
            DEPENDS fil
            COMMENT "Copying Python extension and stubs to python/tissu/"
            VERBATIM
    )
endif ()

if (TISSU_COPY_BLENDER_MODULE)
    add_custom_target(tissu_blender_module ALL
            COMMAND ${CMAKE_COMMAND} -E make_directory "${PROJECT_SOURCE_DIR}/blender/libs"
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "$<TARGET_FILE:fil>" "${STUB_OUTPUT}" "${PROJECT_SOURCE_DIR}/blender/libs"
            DEPENDS fil
            COMMENT "Copying Python extension and stubs to blender/libs/"
            VERBATIM
    )
endif ()

# scikit-build-core installs only the python component in wheels.
install(TARGETS fil
        LIBRARY DESTINATION tissu COMPONENT python
        RUNTIME DESTINATION tissu COMPONENT python
)
install(FILES "${STUB_OUTPUT}" DESTINATION tissu COMPONENT python)
