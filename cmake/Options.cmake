include(CTest)
include(CMakeDependentOption)

option(TISSU_BUILD_VIEWER "Build the OpenGL viewer" ON)
option(TISSU_BUILD_BENCHMARKS "Build the solver benchmarks" ON)
option(TISSU_ENABLE_TRACY "Enable Tracy Profiler" OFF)
option(TISSU_ENABLE_ALEMBIC "Enable Alembic animation export" ON)
option(TISSU_USE_CCACHE "Cache C and C++ compilation with ccache" OFF)
option(TISSU_BUILD_PYTHON "Build the python bindings of Tissu" ON)
option(TISSU_COPY_PYTHON_ARTIFACTS "Copy native artifacts to python/tissu for development" ON)
option(TISSU_COPY_BLENDER_MODULE "Copy the native module to blender/libs" OFF)

cmake_dependent_option(
        TISSU_GENERATE_PYTHON_STUBS "Generate and copy Python stubs when stubgen is available" ON
        "TISSU_COPY_PYTHON_ARTIFACTS;NOT TISSU_BUILD_VIEWER" OFF
)
mark_as_advanced(TISSU_GENERATE_PYTHON_STUBS)
