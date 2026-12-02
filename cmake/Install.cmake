include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

set(tissu_package_dir "${CMAKE_INSTALL_LIBDIR}/cmake/Tissu")
set(tissu_include_dir "${CMAKE_INSTALL_INCLUDEDIR}/tissu")
set(tissu_eigen_include_dir "${tissu_include_dir}/vendor/eigen3")

set_target_properties(TissuCore PROPERTIES EXPORT_NAME Core)
target_include_directories(TissuCore INTERFACE "$<INSTALL_INTERFACE:${tissu_include_dir}>")

set_target_properties(tissu_eigen PROPERTIES EXPORT_NAME Eigen)
target_include_directories(tissu_eigen SYSTEM INTERFACE "$<INSTALL_INTERFACE:${tissu_eigen_include_dir}>")

install(TARGETS TissuCore tissu_eigen
        EXPORT TissuTargets
        ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}"
)
install(DIRECTORY "${PROJECT_SOURCE_DIR}/core/include/"
        DESTINATION "${tissu_include_dir}"
)
install(FILES "${PROJECT_SOURCE_DIR}/LICENSE"
        DESTINATION "${CMAKE_INSTALL_DATADIR}/licenses/Tissu"
)
install(DIRECTORY "${eigen_SOURCE_DIR}/Eigen"
        DESTINATION "${tissu_eigen_include_dir}"
)
file(GLOB tissu_eigen_licenses "${eigen_SOURCE_DIR}/COPYING.*")
install(FILES ${tissu_eigen_licenses}
        DESTINATION "${CMAKE_INSTALL_DATADIR}/licenses/Tissu/Eigen"
)
install(EXPORT TissuTargets
        NAMESPACE Tissu::
        DESTINATION "${tissu_package_dir}"
)

configure_package_config_file(
        "${CMAKE_CURRENT_LIST_DIR}/TissuConfig.cmake.in"
        "${CMAKE_CURRENT_BINARY_DIR}/TissuConfig.cmake"
        INSTALL_DESTINATION "${tissu_package_dir}"
)
write_basic_package_version_file(
        "${CMAKE_CURRENT_BINARY_DIR}/TissuConfigVersion.cmake"
        COMPATIBILITY SameMajorVersion
)
install(FILES
        "${CMAKE_CURRENT_BINARY_DIR}/TissuConfig.cmake"
        "${CMAKE_CURRENT_BINARY_DIR}/TissuConfigVersion.cmake"
        DESTINATION "${tissu_package_dir}"
)
