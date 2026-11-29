cmake_minimum_required(VERSION 3.13)
include($ENV{PICO_SDK_PATH}/pico_sdk_init.cmake)
project(pwmvid C CXX ASM)
pico_sdk_init()

# Board family: enable at most one (see firmware/board.h).
#   RP2350A  = Pico 2                       (ADC on GP26-GP29 only)
#   RP2350B  = Pico 2 W / Waveshare Plus-W  (ADC on GP40-GP47)   <- default
option(BOARD_RP2350A "Build for RP2350A (Pico 2)" OFF)
option(BOARD_RP2350B "Build for RP2350B (Pico 2 W / Plus-W)" OFF)

# DEBUG: budget oscilloscope build — 400 MHz overclock + NVVDD ADC trace
# (PIN_NVVDD_ADC in board.h: GP42 on RP2350B, GP26 on RP2350A).
# Normal build: stock clocks, no ADC, no ADC-pin wire.
option(DEBUG "Debug build: 400 MHz OC + NVVDD ADC trace" OFF)
# NVVDD_ADC: enable the ADC trace at STOCK clocks (150 MHz, ~1.56 MSa/s).
# Independent of DEBUG so the rail can be watched without the 400 MHz OC that
# does not come up on every RP2350A board.
option(NVVDD_ADC "Enable NVVDD ADC trace at stock clocks" OFF)

if(BOARD_RP2350A AND BOARD_RP2350B)
    message(FATAL_ERROR "enable only one of BOARD_RP2350A / BOARD_RP2350B")
endif()

if(BOARD_RP2350A)
    set(BOARD_DEF BOARD_RP2350A)
elseif(BOARD_RP2350B)
    set(BOARD_DEF BOARD_RP2350B)
else()
    set(BOARD_DEF BOARD_RP2350B)
    message(STATUS "pico-ga100vfi: no family given, defaulting to RP2350B")
endif()
message(STATUS "pico-ga100vfi: board family = ${BOARD_DEF}")

set(BOARD_DEFS ${BOARD_DEF})
if(DEBUG)
    list(APPEND BOARD_DEFS DEBUG)
    message(STATUS "pico-ga100vfi: DEBUG build (400 MHz + NVVDD ADC)")
elseif(NVVDD_ADC)
    list(APPEND BOARD_DEFS NVVDD_ADC)
    message(STATUS "pico-ga100vfi: NVVDD ADC trace at stock clocks")
else()
    message(STATUS "pico-ga100vfi: normal build (stock clocks, no ADC)")
endif()

add_executable(pwmvid pwmvid.c reset_1200.c)
target_compile_definitions(pwmvid PRIVATE ${BOARD_DEFS})
# pico_stdio_usb links tinyusb_device, which defines LIB_TINYUSB_DEVICE and makes
# the SDK defaults for these two reset paths 0. Force them on so both
# SET_LINE_CODING 1200 and the vendor reset interface are real callbacks, not
# TinyUSB weak stubs. See logs/99-pico-flash-root-cause-2026-11-29.md.
target_compile_definitions(pwmvid PRIVATE
    PICO_STDIO_USB_ENABLE_RESET_VIA_VENDOR_INTERFACE=1
    PICO_STDIO_USB_RESET_INTERFACE_SUPPORT_RESET_TO_BOOTSEL=1
    PICO_STDIO_USB_ENABLE_RESET_VIA_BAUD_RATE=1
    PICO_STDIO_USB_RESET_MAGIC_BAUD_RATE=1200
)
target_link_libraries(pwmvid
    pico_stdlib
    hardware_adc
    hardware_dma
    hardware_clocks
    hardware_vreg
    hardware_i2c
    pico_multicore
    hardware_watchdog
)
pico_enable_stdio_usb(pwmvid 1)
pico_enable_stdio_uart(pwmvid 0)
pico_add_extra_outputs(pwmvid)

# Standalone I2C detection tool (stock clocks; see detect.c).
add_executable(detect detect.c)
target_compile_definitions(detect PRIVATE ${BOARD_DEF})
target_link_libraries(detect
    pico_stdlib
    hardware_i2c
)
pico_enable_stdio_usb(detect 1)
pico_enable_stdio_uart(detect 0)
pico_add_extra_outputs(detect)
