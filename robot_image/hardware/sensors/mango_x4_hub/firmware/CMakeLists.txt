# The MANGO X4 board's firmware (RP2350B, pico-sdk). Built in firmware.sh's container (Dockerfile), not
# by colcon (COLCON_IGNORE).
cmake_minimum_required(VERSION 3.13)

set(PICO_BOARD mango_x4_rp2350b)
set(PICO_BOARD_HEADER_DIRS ${CMAKE_CURRENT_LIST_DIR}/boards)
set(PICO_PLATFORM rp2350-arm-s)
include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(mango_x4_hub C CXX ASM)
pico_sdk_init()

# The firmware: both GPS and the Mega in, packets to the AIPC over USB serial (src/hub.c).
add_executable(hub src/hub.c src/ubx.c)
pico_generate_pio_header(hub ${CMAKE_CURRENT_LIST_DIR}/src/uart_tx.pio)
pico_generate_pio_header(hub ${CMAKE_CURRENT_LIST_DIR}/src/uart_rx.pio)
target_link_libraries(hub pico_stdlib hardware_pio hardware_uart)
target_compile_definitions(hub PRIVATE
    "USBD_MANUFACTURER=\"screamlab\""
    "USBD_PRODUCT=\"six_leg sensor hub\""      # the SDK keeps 19 characters
    PICO_STDIO_USB_STDOUT_TIMEOUT_US=10000)     # a host that stops reading stalls the loop 10 ms at most
target_compile_options(hub PRIVATE -Wall -Wextra)
pico_enable_stdio_usb(hub 1)
pico_enable_stdio_uart(hub 0)
pico_add_extra_outputs(hub)

# Test: the GPS on GP40/41 bridged to USB serial, both ways.
add_executable(gps_bridge src/gps_bridge.c)
target_link_libraries(gps_bridge pico_stdlib hardware_uart)
pico_enable_stdio_usb(gps_bridge 1)
pico_enable_stdio_uart(gps_bridge 0)
pico_add_extra_outputs(gps_bridge)

# Test: the second GPS on GP42/43 (PIO UARTs) bridged to USB serial, both ways.
add_executable(gps2_bridge src/gps2_bridge.c)
pico_generate_pio_header(gps2_bridge ${CMAKE_CURRENT_LIST_DIR}/src/uart_tx.pio)
pico_generate_pio_header(gps2_bridge ${CMAKE_CURRENT_LIST_DIR}/src/uart_rx.pio)
target_link_libraries(gps2_bridge pico_stdlib hardware_pio)
pico_enable_stdio_usb(gps2_bridge 1)
pico_enable_stdio_uart(gps2_bridge 0)
pico_add_extra_outputs(gps2_bridge)
