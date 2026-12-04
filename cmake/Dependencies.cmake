include(FetchContent)

set(CMAKE_POLICY_VERSION_MINIMUM 3.5 CACHE STRING "Minimum policy version for dependencies")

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

# Tissu's installed CMake target depends on these packages.
set(TINYOBJLOADER_INSTALL ON CACHE BOOL "" FORCE)
set(JSON_Install ON CACHE BOOL "" FORCE)
set(JSON_BuildTests OFF CACHE BOOL "" FORCE)

set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)

set(_tissu_build_testing "${BUILD_TESTING}")
set(BUILD_TESTING OFF)
FetchContent_MakeAvailable(eigen tinyobjloader json)

if (TISSU_ENABLE_ALEMBIC)
    set(IMATH_INSTALL ON CACHE BOOL "" FORCE)
    set(IMATH_HALF_USE_LOOKUP_TABLE OFF CACHE BOOL "" FORCE)
    set(ALEMBIC_SHARED_LIBS OFF CACHE BOOL "" FORCE)
    set(USE_TESTS OFF CACHE BOOL "" FORCE)
    set(USE_PYALEMBIC OFF CACHE BOOL "" FORCE)
    set(USE_BINARIES OFF CACHE BOOL "" FORCE)
    set(USE_EXAMPLES OFF CACHE BOOL "" FORCE)

    FetchContent_Declare(
            imath
            GIT_REPOSITORY https://github.com/AcademySoftwareFoundation/Imath.git
            GIT_TAG v3.1.11
            GIT_SHALLOW TRUE
    )

    # The Alembic source patch runs before the Python extension is configured.
    find_package(Python REQUIRED COMPONENTS Interpreter)
    FetchContent_Declare(
            alembic
            GIT_REPOSITORY https://github.com/alembic/alembic.git
            GIT_TAG 1.8.11
            GIT_SHALLOW TRUE
            PATCH_COMMAND "${Python_EXECUTABLE}" "${PROJECT_SOURCE_DIR}/scripts/patch_alembic.py"
    )

    FetchContent_MakeAvailable(imath alembic)
    if (TARGET Imath)
        target_include_directories(Imath INTERFACE
                $<BUILD_INTERFACE:${imath_SOURCE_DIR}/src>
                $<BUILD_INTERFACE:${imath_BINARY_DIR}/src>
        )
    endif ()
endif ()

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
target_include_directories(tissu_eigen SYSTEM INTERFACE "$<BUILD_INTERFACE:${eigen_SOURCE_DIR}>")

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
            GIT_SHALLOW TRUE
    )

    FetchContent_Declare(
            glad
            GIT_REPOSITORY https://github.com/Dav1dde/glad.git
            GIT_TAG v2.0.8
            SOURCE_SUBDIR cmake
            GIT_SHALLOW TRUE
    )

    FetchContent_Declare(
            imgui
            GIT_REPOSITORY https://github.com/ocornut/imgui.git
            GIT_TAG v1.91.5-docking
            GIT_SHALLOW TRUE
    )

    FetchContent_MakeAvailable(glfw glad imgui)
    glad_add_library(glad_gl REPRODUCIBLE API gl:core=4.6)
endif ()
