# Tutorial 01 — Blinky: Understanding the Build Process

Source: [`main.c`](main.c) · CMake target: `blinky` (flash with `blinky_flash`)

Let's walk through the complete journey from C source code to a binary that runs on your microcontroller. This process is fundamental to understanding how bootloaders work, as they manipulate these same binary files.

### Step 1: Writing Your First AVR Program

We'll start with the simplest possible AVR program - a blinking LED. This helps verify your toolchain is working and demonstrates the basic structure:

```c
#include <avr/io.h>
#include <util/delay.h>

int main(void)
{
  DDRB |= (1 << PB5); // Configure LED pin as output

  while (1)
  {
    PORTB ^= (1 << PB5); // Toggle the LED
    _delay_ms(100); // Wait for 100 ms
  }

  return 0;
}
```

This program simply toggles pin PB5 (Arduino pin 13) every 100ms, creating a visible blink.

> [!NOTE]
> `_delay_ms()` needs to know the CPU clock, which is given by the `F_CPU` macro. It is not defined in
> [`main.c`](main.c); instead it is passed on the command line (`-DF_CPU=16000000UL`). The CMake build
> does the same, using the value from [`cmake/board-config.cmake`](../../cmake/board-config.cmake).

### Step 2: Compilation - Source to Object Code

The first step is **compilation** - converting your C source code into machine code that the AVR processor understands:

```bash
cd tutorials/01-blinky
mkdir -p build
avr-gcc -Wall -Os -mmcu=atmega328p -std=c11 -DF_CPU=16000000UL -o build/main.o -c main.c
```

**What this does**: 
- `-mmcu=atmega328p` tells the compiler to generate code specifically for the ATmega328P
- `-DF_CPU=16000000UL` tells `<util/delay.h>` that the CPU runs at 16 MHz
- `-Os` optimizes for size (crucial for microcontrollers with limited flash)
- `-c` compiles to object code without linking
- The output `main.o` contains machine code but isn't executable yet

### Step 3: Linking - Creating the Executable

**Linking** combines your object files and creates the final executable with proper memory addresses:

```bash
avr-gcc -Wall -Os -mmcu=atmega328p -std=c11 -o build/program.elf build/main.o
```

**What this does**:
- Links your object file with AVR standard libraries
- Resolves all function calls and memory addresses
- Creates an ELF (Executable and Linkable Format) file
- The `.elf` file contains your complete program with debugging information

### Step 4: Generating Programming Files

The ELF file contains extra information that the microcontroller doesn't need. We extract just the executable code in formats suitable for programming:

**Intel HEX format** (human-readable, includes addresses):
```bash
avr-objcopy -j .text -j .data -O ihex build/program.elf build/program.hex
```

**Raw binary format** (pure machine code bytes):
```bash
avr-objcopy -j .text -j .data -O binary build/program.elf build/program.bin
```

**What these do**:
- `-j .text -j .data` extracts only the program code and initialized data sections
- Intel HEX includes address information and checksums for reliable programming
- Binary format is the raw bytes that will sit in flash memory
- Most programmers use HEX format, but bootloaders often work with binary

### Step 5: Understanding Your Program's Memory Footprint

Before programming, let's see how much space our program uses:

```bash
avr-size --format=avr --mcu=atmega328p build/program.elf
```

**Typical output**:
```
AVR Memory Usage
----------------
Device: atmega328p

Program:     162 bytes (0.5% Full)
(.text + .data + .bootloader)

Data:          0 bytes (0.0% Full)
(.data + .bss + .noinit)
```

**What this tells us**:
- Our blinky program is only 162 bytes - tiny!
- It uses 0.5% of the ATmega328P's 32KB flash memory
- No RAM is used for variables (data = 0 bytes)

### Step 6: Examining the Generated Machine Code

Let's look at what the compiler actually generated. The raw binary contains these hex bytes:

```
0C 94 34 00 0C 94 3E 00 0C 94 3E 00 0C 94 3E 00
0C 94 3E 00 0C 94 3E 00 0C 94 3E 00 0C 94 3E 00
0C 94 3E 00 0C 94 3E 00 0C 94 3E 00 0C 94 3E 00
0C 94 3E 00 0C 94 3E 00 0C 94 3E 00 0C 94 3E 00
0C 94 3E 00 0C 94 3E 00 0C 94 3E 00 0C 94 3E 00
0C 94 3E 00 0C 94 3E 00 0C 94 3E 00 0C 94 3E 00
0C 94 3E 00 0C 94 3E 00 11 24 1F BE CF EF D8 E0
DE BF CD BF 0E 94 40 00 0C 94 4F 00 0C 94 00 00
25 9A 90 E2 85 B1 89 27 85 B9 2F EF 31 EE 84 E0
21 50 30 40 80 40 E1 F7 00 C0 00 00 F3 CF F8 94
FF CF
```

**Understanding the structure**:
- The first several bytes are the **interrupt vector table** - jump instructions for different interrupts
- `0C 94 34 00` at the very beginning is the **reset vector** - where the processor starts when powered on
- This points to address 0x0034 (byte address 0x0068), where your main program begins
- The repeated `0C 94 3E 00` entries point to a default interrupt handler

**File format conversion** (useful for bootloader development):
```bash
# Convert .hex file to .bin file
avr-objcopy -I ihex -O binary build/program.hex build/program.bin

# Convert .bin file to .hex file
avr-objcopy -I binary -O ihex build/program.bin build/program.hex
```

Here is the content of the output `.bin` file for the blinky program (shown in a Hex Viewer):

![image](https://github.com/m3y54m/simple-avr-bootloader/assets/1549028/3f6d5e52-2eb7-48e1-b77b-d7f25770e6fb)

Here is the content of the output `.hex` file for the blinky program (see [Intel HEX File Format](https://microchipdeveloper.com/ipe:sqtp-hex-file-format)):

![image](https://github.com/m3y54m/simple-avr-bootloader/assets/1549028/43bb30ea-5cfd-4bab-9002-a3bfe7651469)

You don't have to type these commands yourself: `cmake --build --preset default` runs the same steps
for every image and puts `blinky.elf`, `blinky.hex`, `blinky.bin` and `blinky.map` in
`build/tutorials/01-blinky/`.

This build process is exactly what happens when you create firmware for bootloader updates - your application gets compiled into a binary file that the bootloader can program into flash memory.

---

[Back to README](../../README.md) | Next: [02 — Hardcoded Bootloader](../02-hardcoded-bootloader/README.md) →
