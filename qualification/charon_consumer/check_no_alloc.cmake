# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>
#
# Fails the build when the linked image defines or references a heap allocator or C++
# exception/RTTI runtime. Usage: cmake -DNM=<arm-none-eabi-nm> -DELF=<image.elf> -P <this>

execute_process(COMMAND ${NM} ${ELF} OUTPUT_VARIABLE _syms RESULT_VARIABLE _rc)
if(NOT _rc EQUAL 0)
    message(FATAL_ERROR "nm failed on ${ELF}")
endif()

set(_forbidden
    malloc free calloc realloc _malloc_r _free_r _calloc_r _realloc_r _sbrk _sbrk_r
    _Znwj _Znaj _ZdlPv _ZdaPv _ZdlPvj _ZdaPvj _ZnwjRKSt9nothrow_t _ZnajRKSt9nothrow_t
    __cxa_allocate_exception __cxa_throw __cxa_begin_catch __gxx_personality_v0
    __cxa_atexit __cxa_guard_acquire __dynamic_cast
)
set(_found "")
foreach(_sym IN LISTS _forbidden)
    if(_syms MATCHES "[ \t][A-Za-z][ \t]${_sym}\n")
        list(APPEND _found ${_sym})
    endif()
endforeach()
if(_found)
    message(FATAL_ERROR "no-alloc check FAILED for ${ELF}: ${_found}")
endif()
message(STATUS "no-alloc check: none of [${_forbidden}] in ${ELF}")
