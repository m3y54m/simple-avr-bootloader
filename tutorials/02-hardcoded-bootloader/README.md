# Tutorial 02 — Self-Programming: The Hardcoded Bootloader

Source: [`main.c`](main.c) · CMake target: `hardcoded_bootloader` (flash with `hardcoded_bootloader_flash`)

> [!IMPORTANT]
> This bootloader is linked at the boot section start address, so the fuses must be set first (`cmake --build build --target write_fuses`). See [docs/memory-map.md](../../docs/memory-map.md).

Now that we understand the build process, let's see how a bootloader can manipulate these binary files. Our hardcoded bootloader demonstrates **self-programming** - the ability for a microcontroller to modify its own flash memory while running.

### The Goal

This example shows how a bootloader can:
1. Check if an application exists in flash memory
2. If not, install a pre-compiled application (our 162-byte blinky)
3. Jump to the installed application

This is the foundation of all bootloader operations - the ability to write new code to flash and execute it.

### The Implementation

```c
#define F_CPU 16000000UL

#include <avr/io.h>
#include <util/delay.h>
#include <avr/boot.h>
#include <avr/interrupt.h>
#include <avr/pgmspace.h>

// This array contains the exact binary we generated in the previous step
// It's the compiled blinky program stored as raw data
uint8_t hardcoded_blinky_bin[] = {
    0x0C, 0x94, 0x34, 0x00, 0x0C, 0x94, 0x3E, 0x00, 0x0C, 0x94, 0x3E, 0x00, 0x0C, 0x94, 0x3E, 0x00, 0x0C, 0x94,
    0x3E, 0x00, 0x0C, 0x94, 0x3E, 0x00, 0x0C, 0x94, 0x3E, 0x00, 0x0C, 0x94, 0x3E, 0x00, 0x0C, 0x94, 0x3E, 0x00,
    0x0C, 0x94, 0x3E, 0x00, 0x0C, 0x94, 0x3E, 0x00, 0x0C, 0x94, 0x3E, 0x00, 0x0C, 0x94, 0x3E, 0x00, 0x0C, 0x94,
    0x3E, 0x00, 0x0C, 0x94, 0x3E, 0x00, 0x0C, 0x94, 0x3E, 0x00, 0x0C, 0x94, 0x3E, 0x00, 0x0C, 0x94, 0x3E, 0x00,
    0x0C, 0x94, 0x3E, 0x00, 0x0C, 0x94, 0x3E, 0x00, 0x0C, 0x94, 0x3E, 0x00, 0x0C, 0x94, 0x3E, 0x00, 0x0C, 0x94,
    0x3E, 0x00, 0x0C, 0x94, 0x3E, 0x00, 0x0C, 0x94, 0x3E, 0x00, 0x0C, 0x94, 0x3E, 0x00, 0x11, 0x24, 0x1F, 0xBE,
    0xCF, 0xEF, 0xD8, 0xE0, 0xDE, 0xBF, 0xCD, 0xBF, 0x0E, 0x94, 0x40, 0x00, 0x0C, 0x94, 0x4F, 0x00, 0x0C, 0x94,
    0x00, 0x00, 0x25, 0x9A, 0x90, 0xE2, 0x85, 0xB1, 0x89, 0x27, 0x85, 0xB9, 0x2F, 0xEF, 0x31, 0xEE, 0x84, 0xE0,
    0x21, 0x50, 0x30, 0x40, 0x80, 0x40, 0xE1, 0xF7, 0x00, 0xC0, 0x00, 0x00, 0xF3, 0xCF, 0xF8, 0x94, 0xFF, 0xCF};
```

**What's happening**: We've embedded the complete blinky binary (from the previous section) as a data array in our bootloader. This is like having a firmware image built into the bootloader itself.

### The Self-Programming Function

The heart of any bootloader is the ability to write to flash memory:

```c
/**
 * @brief Programs binary data to flash memory using AVR self-programming
 * 
 * This demonstrates the core bootloader functionality - taking a binary
 * file and writing it to the microcontroller's flash memory.
 */
void write_program(const uint32_t address, const uint8_t *program_buffer, const uint32_t program_buffer_size)
{
  // Disable interrupts - flash programming is timing-critical
  uint8_t sreg_last_state = SREG;
  cli();

  eeprom_busy_wait(); // Ensure EEPROM operations are complete

  // Flash memory must be programmed page by page (128 bytes on ATmega328P)
  for (uint32_t current_page_address = address;
       current_page_address < (address + program_buffer_size);
       current_page_address += SPM_PAGESIZE)
  {
    // Step 1: Erase the page (set all bits to 1)
    boot_page_erase(current_page_address);
    boot_spm_busy_wait();

    // Step 2: Fill the temporary page buffer with new data
    for (uint16_t i = 0; i < SPM_PAGESIZE; i += 2)
    {
      uint16_t current_word = 0xFFFF; // Default to erased state
      
      if ((current_page_address + i) < (address + program_buffer_size))
      {
        // AVR flash is programmed in 16-bit words (little-endian)
        current_word = *program_buffer++;
        current_word |= (*program_buffer++) << 8;
      }

      // Load word into temporary page buffer
      boot_page_fill(current_page_address + i, current_word);
    }

    // Step 3: Write the page buffer to flash memory
    boot_page_write(current_page_address);
    boot_spm_busy_wait();
  }

  // Re-enable flash reading while programming (RWW section)
  boot_rww_enable();
  
  // Restore interrupt state
  SREG = sreg_last_state;
}
```

**Key concepts**:
- **Page-based programming**: Flash memory must be written in fixed-size pages (128 bytes for ATmega328P)
- **Erase before write**: Each page must be erased before new data can be written
- **Word-aligned data**: AVR processes flash data as 16-bit words, not individual bytes
- **Critical sections**: Interrupts must be disabled during flash operations

### The Bootloader Logic

```c
int main(void)
{
  DDRB |= (1 << PB5); // Configure LED for status indication

  // Check if user application exists by examining the reset vector
  // Empty flash reads as 0xFFFF, programmed flash will have actual code
  if (pgm_read_word(0) == 0xFFFF)
  {
    // Visual indication: bootloader is installing application
    // Slow blinks distinguish bootloader activity from application activity
    for (uint8_t i = 0; i < 2; i++)
    {
      PORTB &= ~(1 << PB5); // LED off
      _delay_ms(2000);
      PORTB |= 1 << PB5;    // LED on
      _delay_ms(100);
    }

    // Install the hardcoded application to address 0x0000
    // This is exactly what a real bootloader does with received firmware
    write_program(0x00000, hardcoded_blinky_bin, sizeof(hardcoded_blinky_bin));
  }

  // Transfer control to the user application
  // This is how bootloaders "launch" the main application
  __asm__ __volatile__("jmp 0");
}
```

**The process**:
1. **Check for existing application**: Read the reset vector at address 0x0000
2. **Install if needed**: If flash is empty (0xFFFF), program the hardcoded binary
3. **Jump to application**: Transfer control to address 0x0000 where the application starts

### Observing the Results

When you run this bootloader:

1. **First boot**: LED blinks slowly (2 times) → bootloader installs blinky → LED blinks fast continuously
2. **Subsequent boots**: LED immediately starts blinking fast (application already installed)

This demonstrates the complete bootloader cycle: detect missing firmware, install firmware, run firmware.

---

← Previous: [01 — Blinky](../01-blinky/README.md) | [Back to README](../../README.md) | Next: [03 — UART Protocol](../03-uart-protocol/README.md) →
