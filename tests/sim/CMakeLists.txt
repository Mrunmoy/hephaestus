# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

add_library(hephaestus_sim STATIC
    sim_mmio_bus.cpp
    sim_env.cpp
)

target_include_directories(hephaestus_sim PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_link_libraries(hephaestus_sim PUBLIC
    hephaestus::hal
)

target_compile_features(hephaestus_sim PUBLIC cxx_std_20)
hephaestus_apply_warnings(hephaestus_sim)
if(HEPHAESTUS_ENABLE_SANITIZERS)
    target_compile_options(hephaestus_sim PUBLIC
        -fsanitize=address,undefined -fno-sanitize=vptr -fno-omit-frame-pointer)
    target_link_options(hephaestus_sim PUBLIC
        -fsanitize=address,undefined -fno-sanitize=vptr)
endif()
if(HEPHAESTUS_ENABLE_TSAN)
    target_compile_options(hephaestus_sim PUBLIC
        -fsanitize=thread -fno-omit-frame-pointer)
    target_link_options(hephaestus_sim PUBLIC
        -fsanitize=thread)
endif()
