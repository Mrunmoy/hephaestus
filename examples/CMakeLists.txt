if(NOT TARGET hephaestus::hal)
    cmake_minimum_required(VERSION 3.20)
    project(hephaestus_examples LANGUAGES C CXX ASM)
    set(CMAKE_CXX_STANDARD 20)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
    set(CMAKE_CXX_EXTENSIONS OFF)
    find_package(hephaestus CONFIG REQUIRED)
endif()

if(NOT CMAKE_CROSSCOMPILING)
    add_executable(hephaestus_example_custom_env custom_env/main.cpp)
    target_link_libraries(hephaestus_example_custom_env PRIVATE hephaestus::hal hephaestus::drivers)
    return()
endif()

if(NOT HEPHAESTUS_SOC)
    message(FATAL_ERROR "Set -DHEPHAESTUS_SOC for example cross builds")
endif()

set(_startup "")
foreach(_candidate
        "${CMAKE_CURRENT_SOURCE_DIR}/../hw_tests/startup/${HEPHAESTUS_SOC}"
        "${CMAKE_CURRENT_SOURCE_DIR}/../startup/${HEPHAESTUS_SOC}")
    if(EXISTS "${_candidate}/linker.ld")
        set(_startup "${_candidate}")
    endif()
endforeach()
if(_startup STREQUAL "")
    message(FATAL_ERROR "No startup tree for ${HEPHAESTUS_SOC}")
endif()

function(hephaestus_example target_name board_name)
    cmake_parse_arguments(EX "" "" "SOURCES" ${ARGN})
    add_executable(${target_name}
        ${EX_SOURCES}
        ${_startup}/startup.s
        ${_startup}/system_init.cpp
    )
    target_include_directories(${target_name} PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/boards/${board_name}
        ${CMAKE_CURRENT_SOURCE_DIR}/common
    )
    target_compile_options(${target_name} PRIVATE -fno-exceptions -fno-rtti -fno-unwind-tables)
    target_link_libraries(${target_name} PRIVATE hephaestus::hal hephaestus::drivers)
    target_link_options(${target_name} PRIVATE
        -T${_startup}/linker.ld
        -Wl,--gc-sections
        --specs=nosys.specs
        --specs=nano.specs
        -nostartfiles
    )
    set_target_properties(${target_name} PROPERTIES
        SUFFIX ".elf"
        LINK_DEPENDS "${_startup}/linker.ld"
    )
endfunction()

set(_stm32_examples
    gpio_blink gpio_input uart_hello timer_tick spi_poll i2c_reg adc_poll
    crc_hw rng_hw watchdog_feed flash_info sd_identify usb_device dma_lease
)
set(_zynq_examples
    uart_hello timer_tick spi_poll i2c_reg adc_poll crc_hw rng_hw watchdog_feed
    flash_info sd_identify qspi_id gem_link usb_device dma_lease irq_dispatch
)

if(HEPHAESTUS_SOC STREQUAL "stm32f207zgt6")
    set(_board stm32f207)
    set(_names ${_stm32_examples})
elseif(HEPHAESTUS_SOC STREQUAL "stm32f407zgt6")
    set(_board stm32f407)
    set(_names ${_stm32_examples})
elseif(HEPHAESTUS_SOC STREQUAL "stm32f746zgt6")
    set(_board stm32f746)
    set(_names ${_stm32_examples})
elseif(HEPHAESTUS_SOC STREQUAL "stm32h743iit6")
    set(_board stm32h743)
    set(_names ${_stm32_examples} adc_daq bdma_copy i2c_bdma)
elseif(HEPHAESTUS_SOC STREQUAL "zynq7000")
    set(_board pynq_z2)
    set(_names ${_zynq_examples})
else()
    message(FATAL_ERROR "No examples for HEPHAESTUS_SOC=${HEPHAESTUS_SOC}")
endif()

foreach(_name ${_names})
    if(_name STREQUAL "dma_lease" AND HEPHAESTUS_SOC STREQUAL "zynq7000")
        set(_src dma_lease/zynq.cpp)
    elseif(_name STREQUAL "dma_lease")
        set(_src dma_lease/stm32.cpp)
    else()
        set(_src ${_name}/main.cpp)
    endif()
    hephaestus_example(hephaestus_example_${_name} ${_board} SOURCES ${_src})
endforeach()

hephaestus_example(hephaestus_example_gpio_only ${_board}
    SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/standalone/gpio_only.cpp)
hephaestus_example(hephaestus_example_usb_host ${_board}
    SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/standalone/usb_host_only.cpp)

if(HEPHAESTUS_SOC STREQUAL "zynq7000")
    foreach(_name ${_zynq_examples})
        if(_name STREQUAL "dma_lease")
            set(_src dma_lease/zynq.cpp)
        else()
            set(_src ${_name}/main.cpp)
        endif()
        hephaestus_example(hephaestus_example_zed_${_name} zedboard SOURCES ${_src})
    endforeach()
    hephaestus_example(hephaestus_example_zed_gpio_only zedboard
        SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/standalone/gpio_only.cpp)
    hephaestus_example(hephaestus_example_zed_usb_host zedboard
        SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/standalone/usb_host_only.cpp)
endif()

if(FREERTOS_DIR)
    hephaestus_example(hephaestus_example_freertos ${_board}
        SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/platform/freertos_hook.cpp)
    target_include_directories(hephaestus_example_freertos PRIVATE ${FREERTOS_DIR})
endif()
