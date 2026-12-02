# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>
#
# Reusable CMake helpers (patterned on Charon cmake/charon.cmake).

include_guard(GLOBAL)

function(hephaestus_apply_warnings target)
    target_compile_options(${target} PRIVATE
        -Wall
        -Wextra
        -Wpedantic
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
    if(HEPHAESTUS_ENABLE_SANITIZERS AND NOT CMAKE_CROSSCOMPILING)
        target_compile_options(${target} PRIVATE
            -fsanitize=address,undefined -fno-sanitize=vptr -fno-omit-frame-pointer)
        target_link_options(${target} PRIVATE
            -fsanitize=address,undefined -fno-sanitize=vptr)
    endif()
endfunction()
