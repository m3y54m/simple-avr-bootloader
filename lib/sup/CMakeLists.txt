# Simple UART Protocol (SUP) — MCU-side implementation, see docs/protocol.md.
# The application must provide sup_send_byte().
add_library(sup STATIC src/sup.c)
target_include_directories(sup PUBLIC include)
