# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>
#
# Smoke-consumes an installed hephaestus package (headers always; lib when present).

cmake_minimum_required(VERSION 3.20)
project(hephaestus_consume_smoke LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(hephaestus REQUIRED CONFIG)

add_library(hephaestus_consume_lib STATIC lib_check.cpp)
target_link_libraries(hephaestus_consume_lib PUBLIC hephaestus::hal)

if(NOT CMAKE_CROSSCOMPILING)
    add_executable(hephaestus_consume_smoke main.cpp)
    target_link_libraries(hephaestus_consume_smoke PRIVATE hephaestus_consume_lib)
endif()
