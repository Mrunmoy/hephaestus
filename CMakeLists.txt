# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

cmake_minimum_required(VERSION 3.20)

project(hephaestus
    VERSION 0.2.0
    DESCRIPTION "Hephaestus: freestanding C++20 register-level hardware driver library"
    LANGUAGES C CXX ASM
)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(HEPHAESTUS_BUILD_TESTS "Build host GoogleTest unit tests" ON)
option(HEPHAESTUS_BUILD_HW_TESTS "Build standalone bare-metal hardware and emulation suites" OFF)
option(HEPHAESTUS_BUILD_EXAMPLES "Build user examples" OFF)
option(HEPHAESTUS_ENABLE_SANITIZERS "Enable ASan and UBSan on host builds" OFF)
option(HEPHAESTUS_ENABLE_TSAN "Enable ThreadSanitizer on host builds" OFF)

set(HEPHAESTUS_ROOT_DIR "${CMAKE_CURRENT_SOURCE_DIR}")
list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(hephaestus)

# SoC selection: stm32f207zgt6 | stm32f407zgt6 | stm32f746zgt6 | stm32h743iit6 | zynq7000
if(NOT HEPHAESTUS_SOC)
    if(CMAKE_CROSSCOMPILING)
        message(FATAL_ERROR "Set -DHEPHAESTUS_SOC=<soc> for cross builds")
    else()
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
    add_subdirectory(tests/sim)
    add_subdirectory(tests/core)
    add_subdirectory(tests/drivers)
    add_subdirectory(tests/host)
endif()

if(HEPHAESTUS_BUILD_HW_TESTS AND CMAKE_CROSSCOMPILING)
    add_subdirectory(hw_tests)
endif()

if(HEPHAESTUS_BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()

find_package(Python3 COMPONENTS Interpreter QUIET)
if(Python3_Interpreter_FOUND)
    set(HEPHAESTUS_ARCHIVES "")
    get_target_property(_hal_type hephaestus_hal TYPE)
    if(NOT _hal_type STREQUAL "INTERFACE_LIBRARY")
        list(APPEND HEPHAESTUS_ARCHIVES $<TARGET_FILE:hephaestus_hal>)
    endif()
    if(TARGET hephaestus_drivers)
        get_target_property(_drv_type hephaestus_drivers TYPE)
        if(NOT _drv_type STREQUAL "INTERFACE_LIBRARY")
            list(APPEND HEPHAESTUS_ARCHIVES $<TARGET_FILE:hephaestus_drivers>)
        endif()
    endif()

    if(HEPHAESTUS_ARCHIVES)
        set(_nm_tool "nm")
        set(_size_tool "size")
        if(CMAKE_NM)
            set(_nm_tool "${CMAKE_NM}")
        endif()
        if(CMAKE_SIZE)
            set(_size_tool "${CMAKE_SIZE}")
        endif()
        add_custom_target(hephaestus_verify_no_alloc
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/check_no_alloc.py
                --nm "${_nm_tool}"
                ${HEPHAESTUS_ARCHIVES}
            DEPENDS hephaestus_hal
            COMMENT "Verifying zero dynamic allocation / exception / RTTI symbols"
        )
        add_custom_target(hephaestus_report_footprint
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/report_footprint.py
                --size "${_size_tool}"
                --arch "${HEPHAESTUS_SOC}"
                ${HEPHAESTUS_ARCHIVES}
            DEPENDS hephaestus_hal
            COMMENT "Reporting static flash/RAM footprint"
        )
    endif()
endif()

include(GNUInstallDirs)
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
set(_install_targets hephaestus_hal)
if(TARGET hephaestus_drivers)
    list(APPEND _install_targets hephaestus_drivers)
endif()
install(TARGETS ${_install_targets} EXPORT hephaestusTargets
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
