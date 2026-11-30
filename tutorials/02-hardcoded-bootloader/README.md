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

### The Embedded Application

```c
// The exact 162-byte blinky.bin from tutorial 01, stored in flash (PROGMEM)
// so it does not take up any of the 2 KB of SRAM.
static const uint8_t hardcoded_blinky_bin[] PROGMEM = {
    0x0C, 0x94, 0x34, 0x00, 0x0C, 0x94, 0x3E, 0x00, 0x0C, 0x94, 0x3E, 0x00, 0x0C, 0x94, 0x3E, 0x00, 0x0C, 0x94,
    /* ... */
    0x21, 0x50, 0x30, 0x40, 0x80, 0x40, 0xE1, 0xF7, 0x00, 0xC0, 0x00, 0x00, 0xF3, 0xCF, 0xF8, 0x94, 0xFF, 0xCF};
```

**What's happening**: We've embedded the complete blinky binary (from the previous tutorial) as a constant array in the bootloader. Because the array is in `PROGMEM`, it is read with `pgm_read_word()`/`pgm_read_byte()` instead of a normal pointer dereference.

### Checking for an Application

```c
static bool user_app_exists(void)
{
    // Erased flash reads 0xFFFF; a real application starts with a jump instruction.
    uint16_t app_start_word = pgm_read_word(USER_APP_START_ADDR);
    return (app_start_word != FLASH_EMPTY_WORD);
}
```

### The Self-Programming Function

The heart of any bootloader is writing to flash memory, one page (`SPM_PAGESIZE` = 128 bytes on the ATmega328P) at a time:

```c
static bool load_blinky_app(void)
{
    uint16_t app_size  = sizeof(hardcoded_blinky_bin);
    uint8_t  num_pages = (app_size + SPM_PAGESIZE - 1) / SPM_PAGESIZE; // round up

    for (uint8_t page = 0; page < num_pages; page++)
    {
        uint16_t page_address = page * SPM_PAGESIZE;

        // 1. Fill the temporary page buffer, one 16-bit word at a time
        for (uint16_t i = 0; i < SPM_PAGESIZE; i += WORD_SIZE_BYTES)
        {
            uint16_t byte_offset = page_address + i;
            uint16_t word_data;

            if (byte_offset < app_size - 1)
                word_data = pgm_read_word(&hardcoded_blinky_bin[byte_offset]);
            else if (byte_offset == app_size - 1)
                word_data = pgm_read_byte(&hardcoded_blinky_bin[byte_offset]) | 0xFF00; // odd last byte
            else
                word_data = FLASH_EMPTY_WORD; // pad the rest of the page

            boot_page_fill(page_address + i, word_data);
        }

        // 2. Erase the page, 3. write the buffer to it
        boot_page_erase(page_address);
        boot_spm_busy_wait();
        boot_page_write(page_address);
        boot_spm_busy_wait();

        // 4. Re-enable reading of the application (RWW) section
        boot_rww_enable();

        led_blink(1, 100); // progress: one short blink per page
    }
    return true;
}
```

**Key concepts**:
- **Page-based programming**: Flash memory is written in whole pages (128 bytes on the ATmega328P)
- **Erase before write**: Each page must be erased (all bits set to 1) before it can be programmed
- **Word-aligned data**: The page buffer is filled with 16-bit little-endian words, so an odd final byte is padded with `0xFF`
- **RWW re-enable**: After programming, the application section must be re-enabled before code there can be read or executed

### The Bootloader Logic

```c
int main(void)
{
    // Use the bootloader's own interrupt vector table while it runs
    MCUCR = _BV(IVCE);
    MCUCR = _BV(IVSEL);

    // Make sure a watchdog left running by the application cannot reset us
    cli();
    MCUSR &= ~_BV(WDRF);
    WDTCSR |= _BV(WDCE) | _BV(WDE);
    WDTCSR = 0;
    sei();

    if (!user_app_exists())
    {
        led_init();
        if (!load_blinky_app())
        {
            while (true) // failure: 5 fast blinks, pause, repeat
            {
                led_blink(FAILURE_BLINKS_COUNT, FAILURE_BLINK_DELAY_MS);
                _delay_ms(2000);
            }
        }
    }

    jump_to_user_app();
}

static void __attribute__((noreturn)) jump_to_user_app(void)
{
    wdt_disable();
    MCUCR = _BV(IVCE); // move interrupt vectors back to 0x0000
    MCUCR = 0;
    cli();
    UCSR0B = 0;
    __asm__ __volatile__("clr r1\n\t" "jmp %0" : : "i"(USER_APP_START_ADDR));
    __builtin_unreachable();
}
```

**The process**:
1. **Take over the vectors**: Point the interrupt vector table at the boot section while the bootloader runs
2. **Check for an existing application**: Read the reset vector at address `0x0000`
3. **Install if needed**: If flash is empty (`0xFFFF`), program the hardcoded binary page by page
4. **Jump to the application**: Restore the vector table to `0x0000`, clear `r1` (which the C runtime expects to be zero) and jump to address `0x0000`

### Observing the Results

Flash it with `cmake --build build --target hardcoded_bootloader_flash`. avrdude erases the whole chip before programming, so the application section starts empty:

1. **First boot**: the bootloader finds empty flash, writes blinky (162 bytes = 2 pages, one short LED blink per page) and jumps to it. The LED then toggles every 100 ms.
2. **Subsequent boots**: the bootloader sees a valid reset vector and jumps to blinky immediately.

This demonstrates the complete bootloader cycle: detect missing firmware, install firmware, run firmware.

---

← Previous: [01 — Blinky](../01-blinky/README.md) | [Back to README](../../README.md) | Next: [03 — UART Protocol](../03-uart-protocol/README.md) →
