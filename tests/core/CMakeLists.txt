# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

add_executable(hephaestus_core_tests
    test_result.cpp
    test_mmio_bus.cpp
    test_platform_env.cpp
    test_ownership_and_ring.cpp
)

target_link_libraries(hephaestus_core_tests PRIVATE
    hephaestus_sim
    hephaestus::hal
    GTest::gtest_main
)

hephaestus_apply_warnings(hephaestus_core_tests)
if(HEPHAESTUS_ENABLE_SANITIZERS)
    target_compile_options(hephaestus_core_tests PRIVATE
        -fsanitize=address,undefined -fno-sanitize=vptr -fno-omit-frame-pointer)
    target_link_options(hephaestus_core_tests PRIVATE
        -fsanitize=address,undefined -fno-sanitize=vptr)
endif()
if(HEPHAESTUS_ENABLE_TSAN)
    target_compile_options(hephaestus_core_tests PRIVATE
        -fsanitize=thread -fno-omit-frame-pointer)
    target_link_options(hephaestus_core_tests PRIVATE
        -fsanitize=thread)
endif()

gtest_discover_tests(hephaestus_core_tests)
