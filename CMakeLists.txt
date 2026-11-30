cmake_minimum_required(VERSION 3.13)

# Must be set before project() so CMake uses the AVR cross-compiler.
set(CMAKE_TOOLCHAIN_FILE ${CMAKE_CURRENT_SOURCE_DIR}/cmake/toolchain-avr.cmake CACHE FILEPATH "AVR toolchain file")

project(simple_avr_bootloader C)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

include(cmake/board-config.cmake)
include(cmake/avr-helpers.cmake)

add_compile_options(-Wall -Os -mmcu=${MCU})
add_link_options(-mmcu=${MCU})
add_compile_definitions(
  F_CPU=${F_CPU}
  BAUD=${BAUD}
  MAX_USER_APP_SIZE=${BOOTLOADER_START_ADDRESS}
)

add_subdirectory(lib)
add_subdirectory(tutorials)
add_subdirectory(firmware)

avr_add_chip_targets()
