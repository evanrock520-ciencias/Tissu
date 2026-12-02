cmake_minimum_required(VERSION 3.29)

project(Tissu VERSION 1.1.0 LANGUAGES CXX C)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(Options)
include(Toolchain)
include(Dependencies)

add_subdirectory(core)

if (TISSU_BUILD_VIEWER)
    add_subdirectory(viewer)
endif ()

if (TISSU_BUILD_PYTHON)
    include(Python)
endif()

include(Install)

if (BUILD_TESTING)
    add_subdirectory(tests)
endif ()

if (TISSU_BUILD_BENCHMARKS)
    add_subdirectory(benchmarks)
endif ()
