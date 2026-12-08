#pragma once

/*
  Board feature definitions for the TI AM67 / J722S Cortex-R5F running
  ChibiOS/RT, driven by the AP_HAL_ChibiOS_K3 backend.

  This is a NEW, non-STM32 AP_HAL backend (Strategy A): it bypasses the
  STM32-only ChibiOS hwdef generator and sits on the hand-written AM67
  ChibiOS port (os/hal/ports/TI/AM67, board T3_GEMSTONE_O1_R5F).

  WORK IN PROGRESS (Phase 2 / S1): values below are provisional. The
  HAL_Semaphore/HAL_BinarySemaphore typedefs currently point at the Empty
  backend and will move to ChibiOS_K3:: once that backend lands.
*/

#define HAL_BOARD_NAME "GEMSTONE-O1-R5F"

// R5F @ ~800MHz with DDR backing store: treat as a fast, large-memory target.
#define HAL_CPU_CLASS HAL_CPU_CLASS_1000
#define HAL_MEM_CLASS HAL_MEM_CLASS_1000

/*
  Onboard barometer: ST LPS22DF on MCU_MCSPI0 CS1, read from the ID register
  on hardware 2026-08-02 (WHO_AM_I=0xb4). Named devices live in
  AP_HAL_ChibiOS_K3/SPIDevice.cpp's device_table.
*/
#ifndef HAL_GEMSTONE_BARO_NAME
#define HAL_GEMSTONE_BARO_NAME "lps22df"
#endif

#ifndef HAL_STORAGE_SIZE
#define HAL_STORAGE_SIZE            16384
#endif
#define HAL_STORAGE_SIZE_AVAILABLE  HAL_STORAGE_SIZE

// No IMU wired to the HAL yet (sensor drivers arrive during driver hardening).
#define HAL_INS_DEFAULT HAL_INS_NONE

// Board directory macros (no real filesystem yet; these satisfy AP_Logger /
// AP_Terrain / storage code paths until a storage backend lands).
#ifndef HAL_BOARD_STORAGE_DIRECTORY
#define HAL_BOARD_STORAGE_DIRECTORY "APM"
#endif
#ifndef HAL_BOARD_LOG_DIRECTORY
#define HAL_BOARD_LOG_DIRECTORY "APM/logs"
#endif
#ifndef HAL_BOARD_TERRAIN_DIRECTORY
#define HAL_BOARD_TERRAIN_DIRECTORY "APM/terrain"
#endif

#define CONFIG_HAL_BOARD_SUBTYPE HAL_BOARD_SUBTYPE_CHIBIOS_K3_GEMSTONE_O1

// Currently linked/run from DDR; generous limit until the memory map is finalised.
#ifndef HAL_PROGRAM_SIZE_LIMIT_KB
#define HAL_PROGRAM_SIZE_LIMIT_KB 2048
#endif

/*
  No filesystem backend, so no scripting. build_options.py passes
  AP_SCRIPTING_ENABLED=0 through CXXFLAGS only and drops it from the board
  DEFINES, which leaves the Lua C sources with the default and the
  "Scripting requires a filesystem" error. Set it here, where C sees it too.
*/
#ifndef AP_SCRIPTING_ENABLED
#define AP_SCRIPTING_ENABLED 0
#endif

// Motors are on EHRPWM; there is no FETtec OneWire ESC on this board.
#ifndef AP_FETTEC_ONEWIRE_ENABLED
#define AP_FETTEC_ONEWIRE_ENABLED 0
#endif

/*
  Probe the header I2C bus (MCU_I2C0, bus 1, the only external bus) for every
  I2C compass type, as the Linux hwdef for this board does. A GPS module's
  compass is found without setting anything.
*/
#ifndef AP_COMPASS_PROBING_ENABLED
#define AP_COMPASS_PROBING_ENABLED 1
#endif

/*
  The green and red user LEDs, and a buzzer on header GPIO26 (pin 37), as the
  Linux hwdef for this board has them. Pin numbers are ChibiOS_K3::GPIO's.
*/
#define AP_NOTIFY_GPIO_LED_2_ENABLED 1
#define DEFAULT_NTF_LED_TYPES (Notify_LED_Board)
#define HAL_GPIO_A_LED_PIN 0
#define HAL_GPIO_B_LED_PIN 1
#define HAL_GPIO_LED_ON 1
#define AP_NOTIFY_BUZZER_ENABLED 1
#define HAL_BUZZER_PIN 26

#define HAL_HAVE_BOARD_VOLTAGE 0
#define HAL_HAVE_SERVO_VOLTAGE 0
#define HAL_HAVE_SAFETY_SWITCH 0

/*
  Log over MAVLink.

  This board has no filesystem and no dataflash chip. gem-mavbridge on Linux
  starts the REMOTE_LOG_DATA_BLOCK stream on serial0, writes it to .BIN files
  on the eMMC and acknowledges each block once it is written. Until it has
  started the stream, and whenever it stops acknowledging, the prearm check
  fails with "PreArm: Logging failed", as it does on other boards when the SD
  card is missing. Without gem-mavbridge, set LOG_BACKEND_TYPE=0.
*/
#define HAL_LOGGING_BACKENDS_DEFAULT Backend_Type::MAVLINK

// Concrete Semaphore types for this board (mirrors AP_HAL/board/chibios.h).
// Guarded by __cplusplus: this board header is also reached by C translation
// units (e.g. the Lua sources via lua_common_defs.h -> AP_HAL_Boards.h), and the
// Semaphore header is C++. Without the guard those C files fail to compile.
#ifdef __cplusplus
#include <AP_HAL_ChibiOS_K3/Semaphores.h>
#define HAL_Semaphore ChibiOS_K3::Semaphore
#define HAL_BinarySemaphore ChibiOS_K3::BinarySemaphore
#endif
