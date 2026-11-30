avr_add_executable(hardcoded_bootloader
  SOURCES main.c
  START_ADDRESS ${BOOTLOADER_START_ADDRESS}
)
