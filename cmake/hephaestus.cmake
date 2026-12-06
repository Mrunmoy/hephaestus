# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>
#
# Reusable CMake helpers (aligned with Charon and Iris engineering standards).

include_guard(GLOBAL)

function(hephaestus_apply_warnings target)
    target_compile_options(${target} PRIVATE
        -Wall
        -Wextra
        -Wpedantic
        -Wconversion
        -Wsign-conversion
        -Wshadow
        -Werror
    )
endfunction()

function(hephaestus_apply_embedded_flags target)
    target_compile_options(${target} PRIVATE
        -fno-exceptions
        -fno-rtti
        -ffunction-sections
        -fdata-sections
        -fno-unwind-tables
    )
    if(HEPHAESTUS_ENABLE_SANITIZERS AND HEPHAESTUS_ENABLE_TSAN)
        message(FATAL_ERROR "HEPHAESTUS_ENABLE_SANITIZERS and HEPHAESTUS_ENABLE_TSAN are mutually exclusive")
    endif()
    if(HEPHAESTUS_ENABLE_SANITIZERS AND NOT CMAKE_CROSSCOMPILING)
        target_compile_options(${target} PRIVATE
            -fsanitize=address,undefined -fno-sanitize=vptr -fno-omit-frame-pointer)
        target_link_options(${target} PRIVATE
            -fsanitize=address,undefined -fno-sanitize=vptr)
    endif()
    if(HEPHAESTUS_ENABLE_TSAN AND NOT CMAKE_CROSSCOMPILING)
        target_compile_options(${target} PRIVATE
            -fsanitize=thread -fno-omit-frame-pointer)
        target_link_options(${target} PRIVATE
            -fsanitize=thread)
    endif()
endfunction()
