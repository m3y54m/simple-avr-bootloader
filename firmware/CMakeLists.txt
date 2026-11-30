avr_add_executable(bootloader
  SOURCES bootloader/main.c
  LINK sup boot_sync
  START_ADDRESS ${BOOTLOADER_START_ADDRESS}
)

avr_add_executable(app
  SOURCES app/main.c
  LINK sup boot_sync
)

# Flash bootloader and app in a single avrdude session.
add_custom_target(firmware_flash
  COMMAND avrdude ${_AVRDUDE_BASE_ARGS}
          -U flash:w:$<TARGET_FILE_DIR:app>/app.hex:i
          -U flash:w:$<TARGET_FILE_DIR:bootloader>/bootloader.hex:i
  DEPENDS bootloader app
  COMMENT "Flashing bootloader + app to ${MCU} using ${AVRDUDE_PROGRAMMER}"
  VERBATIM
)
