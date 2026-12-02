set(CORE_SOURCES
    src/physics/Particle.cpp
    src/physics/Solver.cpp
    src/physics/Constraint.cpp
    src/physics/ContactConstraint.cpp
    src/physics/DistanceConstraint.cpp
    src/physics/BendingConstraint.cpp
    src/physics/PinConstraint.cpp
    src/physics/AttachmentConstraint.cpp
    src/physics/VolumeConstraint.cpp
    src/physics/StitchConstraint.cpp
    src/physics/ConstraintGraph.cpp
    src/physics/Collider.cpp
    src/physics/PlaneCollider.cpp
    src/physics/SphereCollider.cpp
    src/physics/CapsuleCollider.cpp
    src/physics/MeshCollider.cpp
    src/physics/Force.cpp
    src/physics/GravityForce.cpp
    src/physics/AerodynamicForce.cpp
    src/data-structures/SpatialHash.cpp
    src/data-structures/BVH.cpp
    src/engine/ClothMesh.cpp
    src/engine/Cloth.cpp
    src/engine/World.cpp
    src/io/OBJLoader.cpp
    src/io/OBJExporter.cpp
    src/io/ConfigLoader.cpp
    src/io/SceneLoader.cpp
    src/io/SceneExporter.cpp
    src/io/StateSerializer.cpp
    src/utils/Logger.cpp
)

add_library(TissuCore STATIC ${CORE_SOURCES})
add_library(Tissu::Core ALIAS TissuCore)
target_compile_features(TissuCore PUBLIC cxx_std_17)
tissu_enable_warnings(TissuCore)

target_link_libraries(TissuCore PUBLIC Eigen3::Eigen)
target_link_libraries(TissuCore PUBLIC nlohmann_json::nlohmann_json)
target_link_libraries(TissuCore PRIVATE tinyobjloader)
target_link_libraries(TissuCore PRIVATE OpenMP::OpenMP_CXX)

if (TISSU_ENABLE_ALEMBIC)
    if (NOT TARGET Alembic::Alembic)
        find_package(Alembic REQUIRED)
    endif ()
    if (NOT TARGET Imath::Imath)
        find_package(Imath REQUIRED)
    endif ()

    target_sources(TissuCore PRIVATE src/io/AlembicExporter.cpp)
    target_link_libraries(TissuCore PRIVATE Alembic::Alembic Imath::Imath)
    target_compile_definitions(TissuCore PUBLIC TISSU_HAS_ALEMBIC)
else ()
    target_sources(TissuCore PRIVATE src/io/AlembicExporterStub.cpp)
endif ()

if (TISSU_ENABLE_TRACY)
    target_link_libraries(TissuCore PRIVATE Tracy::TracyClient)
    target_compile_definitions(TissuCore PRIVATE TISSU_ENABLE_TRACY)
endif ()



target_include_directories(TissuCore PUBLIC 
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
