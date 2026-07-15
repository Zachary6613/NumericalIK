cmake_minimum_required(VERSION 3.20)

project(NumericalIK VERSION 1.0.0 LANGUAGES CXX)

option(NUMERICAL_IK_BUILD_DEMO "Build the NumericalIK demo" ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Qt6 REQUIRED COMPONENTS Core Gui)

add_library(NumericalIK
    src/Solver.cpp
)
add_library(NumericalIK::NumericalIK ALIAS NumericalIK)

target_include_directories(NumericalIK
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

target_link_libraries(NumericalIK
    PUBLIC
        Qt6::Core
        Qt6::Gui
)

set_target_properties(NumericalIK PROPERTIES
    VERSION ${PROJECT_VERSION}
    SOVERSION ${PROJECT_VERSION_MAJOR}
    EXPORT_NAME NumericalIK
)

if(NUMERICAL_IK_BUILD_DEMO)
    add_subdirectory(demo)
endif()

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

install(TARGETS NumericalIK
    EXPORT NumericalIKTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)

install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

configure_package_config_file(
    cmake/NumericalIKConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/NumericalIKConfig.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/NumericalIK
)

write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/NumericalIKConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
)

install(EXPORT NumericalIKTargets
    FILE NumericalIKTargets.cmake
    NAMESPACE NumericalIK::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/NumericalIK
)

install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/NumericalIKConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/NumericalIKConfigVersion.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/NumericalIK
)
