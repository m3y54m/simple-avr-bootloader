# Host-side unit tests for portable libraries (built with the native compiler, not avr-gcc):
#   cmake -S tests/host -B build-host-tests && cmake --build build-host-tests && ctest --test-dir build-host-tests
cmake_minimum_required(VERSION 3.13)
project(simple_avr_bootloader_host_tests C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

enable_testing()

set(LIB_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../lib)

add_executable(test_sup test_sup.c ${LIB_DIR}/sup/src/sup.c)
target_include_directories(test_sup PRIVATE ${LIB_DIR}/sup/include)
target_compile_options(test_sup PRIVATE -Wall -Wextra -Werror)

# MinGW's GCC has no ASan/UBSan runtime.
if(NOT WIN32)
  target_compile_options(test_sup PRIVATE -fsanitize=address,undefined)
  target_link_options(test_sup PRIVATE -fsanitize=address,undefined)
endif()

add_test(NAME sup COMMAND test_sup)
