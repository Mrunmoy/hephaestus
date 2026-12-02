# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

cmake_minimum_required(VERSION 3.20)

project(hephaestus
    VERSION 0.1.0
    DESCRIPTION "Hephaestus: register-level HAL for Cortex-M and Zynq-7000"
    LANGUAGES C CXX ASM
)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(HEPHAESTUS_BUILD_TESTS "Build host GoogleTest unit tests" ON)
option(HEPHAESTUS_ENABLE_SANITIZERS "Enable ASan and UBSan on host builds" OFF)

set(HEPHAESTUS_ROOT_DIR "${CMAKE_CURRENT_SOURCE_DIR}")
list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(hephaestus)

# SoC selection: stm32f207zgt6 | stm32f407zgt6 | stm32h743iit6 | zynq7000
if(NOT HEPHAESTUS_SOC)
    if(CMAKE_CROSSCOMPILING)
        message(FATAL_ERROR "Set -DHEPHAESTUS_SOC=<soc> for cross builds")
    else()
        # Host tests do not compile SoC MMIO sources.
        set(HEPHAESTUS_SOC "host")
    endif()
endif()

if(HEPHAESTUS_BUILD_TESTS AND NOT CMAKE_CROSSCOMPILING)
    enable_testing()
    include(GoogleTest)
    find_package(GTest QUIET)
    if(NOT GTest_FOUND)
        include(FetchContent)
        FetchContent_Declare(
            googletest
            GIT_REPOSITORY https://github.com/google/googletest.git
            GIT_TAG v1.14.0
            GIT_SHALLOW TRUE
        )
        set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
        set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
        FetchContent_MakeAvailable(googletest)
    endif()
endif()

add_subdirectory(src)

if(HEPHAESTUS_BUILD_TESTS AND NOT CMAKE_CROSSCOMPILING)
    add_subdirectory(tests/host)
endif()

include(GNUInstallDirs)
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(TARGETS hephaestus_hal EXPORT hephaestusTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)
install(EXPORT hephaestusTargets
    FILE hephaestusTargets.cmake
    NAMESPACE hephaestus::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/hephaestus
)
include(CMakePackageConfigHelpers)
configure_package_config_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/cmake/hephaestusConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/hephaestusConfig.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/hephaestus
)
write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/hephaestusConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
)
install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/hephaestusConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/hephaestusConfigVersion.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/hephaestus
)
