cmake_minimum_required(VERSION 3.29)

if (POLICY CMP0135)
    cmake_policy(SET CMP0135 NEW)
endif ()

project(
        Tissu
        VERSION 1.0.0
        LANGUAGES CXX C
)

set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)

if (MSVC)
    add_compile_definitions(_USE_MATH_DEFINES)
endif ()

include(FetchContent)
include(CTest)

# Older third-party projects still request policies removed by CMake 4.
set(CMAKE_POLICY_VERSION_MINIMUM 3.5 CACHE STRING "Minimum policy version for dependencies")

option(TISSU_BUILD_BENCHMARKS "Build the solver benchmarks" ON)
option(TISSU_ENABLE_TRACY "Enable Tracy Profiler" OFF)
option(TISSU_USE_CCACHE "Cache C and C++ compilation with ccache" OFF)
option(TISSU_COPY_PYTHON_ARTIFACTS "Copy native artifacts into the checkout for development" ON)

if (TISSU_USE_CCACHE)
    find_program(CCACHE_EXECUTABLE ccache REQUIRED)
    set(CMAKE_C_COMPILER_LAUNCHER "${CCACHE_EXECUTABLE}")
    set(CMAKE_CXX_COMPILER_LAUNCHER "${CCACHE_EXECUTABLE}")
endif ()

find_package(Python REQUIRED COMPONENTS Interpreter Development.Module)
set(PYBIND11_FINDPYTHON ON)

# Tissu Dependencies
FetchContent_Declare(
        eigen
        GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
        GIT_TAG 3.4.0
        GIT_SHALLOW TRUE
        # Populate headers without configuring Eigen's BLAS/LAPACK projects.
        SOURCE_SUBDIR tissu-headers-only
)

FetchContent_Declare(
        tinyobjloader
        GIT_REPOSITORY https://github.com/tinyobjloader/tinyobjloader.git
        GIT_TAG release
        GIT_SHALLOW TRUE
)

FetchContent_Declare(
        json
        URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz
        URL_HASH SHA256=d6c65aca6b1ed68e7a182f4757257b107ae403032760ed6ef121c9d55e81757d
)

FetchContent_Declare(
        pybind11
        GIT_REPOSITORY https://github.com/pybind/pybind11.git
        GIT_TAG v3.1.0
        GIT_SHALLOW TRUE
        FIND_PACKAGE_ARGS 3.1 CONFIG
)

FetchContent_Declare(
        imath
        GIT_REPOSITORY https://github.com/AcademySoftwareFoundation/Imath.git
        GIT_TAG v3.1.11
        GIT_SHALLOW TRUE
)

FetchContent_Declare(
        alembic
        GIT_REPOSITORY https://github.com/alembic/alembic.git
        GIT_TAG 1.8.11
        GIT_SHALLOW TRUE
        PATCH_COMMAND "${Python_EXECUTABLE}" "${CMAKE_SOURCE_DIR}/scripts/patch_alembic.py"
)

set(TINYOBJLOADER_INSTALL OFF CACHE BOOL "" FORCE)
set(JSON_BuildTests OFF CACHE BOOL "" FORCE)
set(PYBIND11_INSTALL OFF CACHE BOOL "" FORCE)
set(PYBIND11_TEST OFF CACHE BOOL "" FORCE)

# Imath & Alembic configuration
set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)
set(IMATH_INSTALL OFF CACHE BOOL "" FORCE)
set(IMATH_HALF_USE_LOOKUP_TABLE OFF CACHE BOOL "" FORCE)
set(ALEMBIC_SHARED_LIBS OFF CACHE BOOL "" FORCE)
set(USE_TESTS OFF CACHE BOOL "" FORCE)
set(USE_PYALEMBIC OFF CACHE BOOL "" FORCE)
set(USE_BINARIES OFF CACHE BOOL "" FORCE)
set(USE_EXAMPLES OFF CACHE BOOL "" FORCE)

# Keep third-party tests separate from Tissu's own suite.
set(_tissu_build_testing "${BUILD_TESTING}")
set(BUILD_TESTING OFF)
FetchContent_MakeAvailable(eigen tinyobjloader json pybind11 imath alembic)

if (TISSU_ENABLE_TRACY)
    set(TRACY_ENABLE ON CACHE BOOL "" FORCE)
    FetchContent_Declare(
            tracy
            GIT_REPOSITORY https://github.com/wolfpld/tracy.git
            GIT_TAG v0.14.0
            GIT_SHALLOW TRUE
    )
    FetchContent_MakeAvailable(tracy)
endif ()

set(BUILD_TESTING "${_tissu_build_testing}")
unset(_tissu_build_testing)

# Tissu uses Eigen as a header-only dependency. Eigen 3.4 unconditionally
# configures BLAS/LAPACK, which can mix MinGW Fortran with MSVC on Windows.
add_library(tissu_eigen INTERFACE)
add_library(Eigen3::Eigen ALIAS tissu_eigen)
target_include_directories(tissu_eigen SYSTEM INTERFACE "${eigen_SOURCE_DIR}")

if (BUILD_TESTING)
    set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
    set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
    FetchContent_Declare(
            googletest
            GIT_REPOSITORY https://github.com/google/googletest.git
            GIT_TAG v1.15.2
            GIT_SHALLOW TRUE
    )
    FetchContent_MakeAvailable(googletest)
endif ()

if (TISSU_BUILD_BENCHMARKS)
    set(BENCHMARK_ENABLE_TESTING OFF CACHE BOOL "" FORCE)
    set(BENCHMARK_ENABLE_GTEST_TESTS OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(
            googlebenchmark
            GIT_REPOSITORY https://github.com/google/benchmark.git
            GIT_TAG v1.9.1
            GIT_SHALLOW TRUE
    )
    FetchContent_MakeAvailable(googlebenchmark)
endif ()

if (TARGET Imath)
    target_include_directories(Imath INTERFACE
            $<BUILD_INTERFACE:${imath_SOURCE_DIR}/src>
            $<BUILD_INTERFACE:${imath_BINARY_DIR}/src>
    )
endif ()


if (APPLE)
    execute_process(
            COMMAND brew --prefix libomp
            OUTPUT_VARIABLE LIBOMP_PREFIX
            OUTPUT_STRIP_TRAILING_WHITESPACE
    )
    set(OpenMP_C_FLAGS "-Xpreprocessor -fopenmp -I${LIBOMP_PREFIX}/include")
    set(OpenMP_CXX_FLAGS "-Xpreprocessor -fopenmp -I${LIBOMP_PREFIX}/include")
    set(OpenMP_C_LIB_NAMES "omp")
    set(OpenMP_CXX_LIB_NAMES "omp")
    set(OpenMP_omp_LIBRARY "${LIBOMP_PREFIX}/lib/libomp.dylib")
endif ()

find_package(OpenMP REQUIRED)

# Viewer
option(TISSU_BUILD_VIEWER "Build the OpenGL viewer" ON)
if (TISSU_BUILD_VIEWER)
    set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
    set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)

    # Viewer Dependencies
    FetchContent_Declare(
            glfw
            GIT_REPOSITORY https://github.com/glfw/glfw.git
            GIT_TAG 3.3.8
            GIT_SHALLOW true
    )

    FetchContent_Declare(
            glad
            GIT_REPOSITORY https://github.com/Dav1dde/glad.git
            GIT_TAG v2.0.8
            SOURCE_SUBDIR cmake
            GIT_SHALLOW true
    )

    FetchContent_Declare(
            imgui
            GIT_REPOSITORY https://github.com/ocornut/imgui.git
            GIT_TAG v1.91.5-docking
            GIT_SHALLOW true
    )

    FetchContent_MakeAvailable(glfw glad imgui)
    glad_add_library(glad_gl REPRODUCIBLE API gl:core=4.6)
endif ()

add_subdirectory(core)

if (TISSU_BUILD_VIEWER)
    add_subdirectory(viewer)
endif ()

# Python bindings library
pybind11_add_module(_cloth_sdk_core
        python/src/bindings.cpp
        python/src/bindings_core.cpp
        python/src/bindings_physics.cpp
        python/src/bindings_engine.cpp
        python/src/bindings_io.cpp
)
target_link_libraries(_cloth_sdk_core PRIVATE TissuCore)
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
    # Python stubs
    find_program(STUBGEN_EXECUTABLE stubgen)

    if (STUBGEN_EXECUTABLE AND NOT TISSU_BUILD_VIEWER)
        set(STUB_OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/_cloth_sdk_core.pyi)

        add_custom_command(
                OUTPUT ${STUB_OUTPUT}
                COMMAND ${CMAKE_COMMAND} -E rm -f ${STUB_OUTPUT}
                COMMAND ${CMAKE_COMMAND} -E env
                "PYTHONPATH=$<TARGET_FILE_DIR:_cloth_sdk_core>"
                ${STUBGEN_EXECUTABLE}
                -m _cloth_sdk_core
                --output ${CMAKE_CURRENT_BINARY_DIR}
                DEPENDS _cloth_sdk_core
                WORKING_DIRECTORY $<TARGET_FILE_DIR:_cloth_sdk_core>
                COMMENT "Generating Python stubs for _cloth_sdk_core"
        )

        add_custom_target(_cloth_sdk_core_stubs ALL DEPENDS ${STUB_OUTPUT})
    endif ()

    # Moving library
    add_custom_command(
            TARGET _cloth_sdk_core POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy
            $<TARGET_FILE:_cloth_sdk_core>
            ${CMAKE_SOURCE_DIR}/python/tissu/$<TARGET_FILE_NAME:_cloth_sdk_core>
            COMMENT "Copying _cloth_sdk_core to python/tissu/"
    )

    add_custom_command(
            TARGET _cloth_sdk_core POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy
            $<TARGET_FILE:_cloth_sdk_core>
            ${CMAKE_SOURCE_DIR}/blender/libs/$<TARGET_FILE_NAME:_cloth_sdk_core>
            COMMENT "Copying _cloth_sdk_core to blender/libs/"
    )

    # Moving stubs
    if (STUBGEN_EXECUTABLE AND NOT TISSU_BUILD_VIEWER)
        add_custom_command(
                TARGET _cloth_sdk_core_stubs POST_BUILD
                COMMAND ${CMAKE_COMMAND} -E copy
                ${STUB_OUTPUT}
                ${CMAKE_SOURCE_DIR}/python/tissu/_cloth_sdk_core.pyi
                COMMENT "Copying stubs to python/tissu/"
        )
    endif ()
endif ()

# Only this component is installed into Python wheels by scikit-build-core.
install(TARGETS _cloth_sdk_core
        LIBRARY DESTINATION tissu COMPONENT python
        RUNTIME DESTINATION tissu COMPONENT python)
if (BUILD_TESTING)
    add_subdirectory(tests)
endif ()

if (TISSU_BUILD_BENCHMARKS)
    add_subdirectory(benchmarks)
endif ()

