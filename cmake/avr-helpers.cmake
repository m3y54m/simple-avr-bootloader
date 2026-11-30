# ---------------------------------------------------------------------------
# Helper functions for building and flashing AVR firmware images.
# ---------------------------------------------------------------------------

set(_AVRDUDE_BASE_ARGS -c ${AVRDUDE_PROGRAMMER} -p ${MCU})
if(AVRDUDE_PORT)
  list(APPEND _AVRDUDE_BASE_ARGS -P ${AVRDUDE_PORT})
endif()

# avr_add_executable(<name>
#   SOURCES <src>...
#   [LINK <target>...]
#   [START_ADDRESS <addr>])
#
# Creates:
#   <name>        -> <name>.elf, plus <name>.hex, <name>.bin, <name>.map and a size report
#   <name>_flash  -> flashes <name>.hex with avrdude
function(avr_add_executable name)
  cmake_parse_arguments(ARG "" "START_ADDRESS" "SOURCES;LINK" ${ARGN})

  add_executable(${name} ${ARG_SOURCES})
  set_target_properties(${name} PROPERTIES SUFFIX ".elf")

  if(ARG_LINK)
    target_link_libraries(${name} PRIVATE ${ARG_LINK})
  endif()

  if(ARG_START_ADDRESS)
    target_link_options(${name} PRIVATE "-Wl,--section-start=.text=${ARG_START_ADDRESS}")
  endif()

  target_link_options(${name} PRIVATE "-Wl,-Map=$<TARGET_FILE_DIR:${name}>/${name}.map")

  add_custom_command(TARGET ${name} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -j .text -j .data -O ihex $<TARGET_FILE:${name}> ${name}.hex
    COMMAND ${CMAKE_OBJCOPY} -j .text -j .data -O binary $<TARGET_FILE:${name}> ${name}.bin
    COMMAND ${CMAKE_SIZE} --format=avr --mcu=${MCU} $<TARGET_FILE:${name}>
    WORKING_DIRECTORY $<TARGET_FILE_DIR:${name}>
    BYPRODUCTS ${CMAKE_CURRENT_BINARY_DIR}/${name}.hex ${CMAKE_CURRENT_BINARY_DIR}/${name}.bin
    COMMENT "[${name}] Generating .hex/.bin for ${MCU}"
    VERBATIM
  )

  add_custom_target(${name}_flash
    COMMAND avrdude ${_AVRDUDE_BASE_ARGS} -U flash:w:${name}.hex:i
    WORKING_DIRECTORY $<TARGET_FILE_DIR:${name}>
    DEPENDS ${name}
    COMMENT "[${name}] Flashing to ${MCU} using ${AVRDUDE_PROGRAMMER}"
    VERBATIM
  )
endfunction()

# Chip-wide maintenance targets.
function(avr_add_chip_targets)
  add_custom_target(erase_chip
    COMMAND avrdude ${_AVRDUDE_BASE_ARGS} -e
    COMMENT "Erasing flash and EEPROM of ${MCU}"
    VERBATIM
  )

  add_custom_target(write_fuses
    COMMAND avrdude ${_AVRDUDE_BASE_ARGS}
            -U lfuse:w:${LFUSE}:m -U hfuse:w:${HFUSE}:m -U efuse:w:${EFUSE}:m
    COMMENT "Writing fuses L=${LFUSE} H=${HFUSE} E=${EFUSE} to ${MCU}"
    VERBATIM
  )

  add_custom_target(read_fuses
    COMMAND avrdude ${_AVRDUDE_BASE_ARGS} -U lfuse:r:-:h -U hfuse:r:-:h -U efuse:r:-:h
    COMMENT "Reading fuses from ${MCU}"
    VERBATIM
  )
endfunction()
