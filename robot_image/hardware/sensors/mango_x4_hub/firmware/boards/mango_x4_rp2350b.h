// MANGO X4-RP2350B (串列舵機多功能驅動板, screamlab/board/MangoW-ROS2.pdf):
// an RP2350B, so 48 GPIOs (the sensors are on GP40-44). Its flash size isn't documented: 2 MB is
// declared, at least what any such board has; the firmware is far smaller.

// pico_cmake_set PICO_PLATFORM=rp2350

#ifndef _BOARDS_MANGO_X4_RP2350B_H
#define _BOARDS_MANGO_X4_RP2350B_H

#define PICO_RP2350A 0      // the B package (QFN-80): GPIO 0-47

// pico_cmake_set_default PICO_FLASH_SIZE_BYTES = (2 * 1024 * 1024)
#ifndef PICO_FLASH_SIZE_BYTES
#define PICO_FLASH_SIZE_BYTES (2 * 1024 * 1024)
#endif

#endif
