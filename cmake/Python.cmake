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

pybind11_add_module(_cloth_sdk_core
        python/src/bindings.cpp
        python/src/bindings_core.cpp
        python/src/bindings_physics.cpp
        python/src/bindings_engine.cpp
        python/src/bindings_io.cpp
)
target_link_libraries(_cloth_sdk_core PRIVATE Tissu::Core)
tissu_enable_warnings(_cloth_sdk_core)

if (TISSU_ENABLE_ALEMBIC)
    target_compile_definitions(_cloth_sdk_core PRIVATE TISSU_ENABLE_ALEMBIC)
endif ()

if (TISSU_BUILD_VIEWER)
    target_sources(_cloth_sdk_core PRIVATE python/src/bindings_viewer.cpp)
    target_link_libraries(_cloth_sdk_core PRIVATE ViewerCore)
    target_compile_definitions(_cloth_sdk_core PRIVATE TISSU_HAS_VIEWER)
endif ()

set_target_properties(_cloth_sdk_core PROPERTIES
        LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
)

if (TISSU_COPY_PYTHON_ARTIFACTS)
    add_custom_command(
            TARGET _cloth_sdk_core POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy
            "$<TARGET_FILE:_cloth_sdk_core>"
            "${PROJECT_SOURCE_DIR}/python/tissu/$<TARGET_FILE_NAME:_cloth_sdk_core>"
            COMMENT "Copying _cloth_sdk_core to python/tissu/"
            VERBATIM
    )
endif ()

if (TISSU_COPY_BLENDER_MODULE)
    add_custom_target(tissu_blender_module ALL
            COMMAND ${CMAKE_COMMAND} -E make_directory "${PROJECT_SOURCE_DIR}/blender/libs"
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "$<TARGET_FILE:_cloth_sdk_core>"
            "${PROJECT_SOURCE_DIR}/blender/libs/$<TARGET_FILE_NAME:_cloth_sdk_core>"
            DEPENDS _cloth_sdk_core
            COMMENT "Copying _cloth_sdk_core to blender/libs/"
            VERBATIM
    )
endif ()

if (TISSU_GENERATE_PYTHON_STUBS)
    find_program(STUBGEN_EXECUTABLE stubgen)
    mark_as_advanced(STUBGEN_EXECUTABLE)

    if (STUBGEN_EXECUTABLE)
        set(STUB_OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/_cloth_sdk_core.pyi")
        add_custom_command(
                OUTPUT "${STUB_OUTPUT}"
                COMMAND ${CMAKE_COMMAND} -E rm -f "${STUB_OUTPUT}"
                COMMAND ${CMAKE_COMMAND} -E env
                "PYTHONPATH=$<TARGET_FILE_DIR:_cloth_sdk_core>"
                "${STUBGEN_EXECUTABLE}"
                -m _cloth_sdk_core
                --output "${CMAKE_CURRENT_BINARY_DIR}"
                DEPENDS _cloth_sdk_core
                WORKING_DIRECTORY "$<TARGET_FILE_DIR:_cloth_sdk_core>"
                COMMENT "Generating Python stubs for _cloth_sdk_core"
                VERBATIM
        )
        add_custom_target(_cloth_sdk_core_stubs ALL DEPENDS "${STUB_OUTPUT}")
        add_custom_command(
                TARGET _cloth_sdk_core_stubs POST_BUILD
                COMMAND ${CMAKE_COMMAND} -E copy "${STUB_OUTPUT}"
                "${PROJECT_SOURCE_DIR}/python/tissu/_cloth_sdk_core.pyi"
                COMMENT "Copying stubs to python/tissu/"
                VERBATIM
        )
    endif ()
endif ()

# scikit-build-core installs only the python component in wheels.
install(TARGETS _cloth_sdk_core
        LIBRARY DESTINATION tissu COMPONENT python
        RUNTIME DESTINATION tissu COMPONENT python
)
