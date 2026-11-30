# Testing

The project has three layers of tests. Together they cover the protocol, the host tools and the real
bootloader firmware, without needing any hardware.

| Layer | What it tests | Where | Run with |
|-------|---------------|-------|----------|
| Host C unit tests | The SUP C library (`lib/sup`), built with the native compiler plus ASan/UBSan | [`tests/host`](../tests/host) | `ctest` (see below) |
| Python tests | The SUP Python library and the uploader's retry logic, against a fake bootloader | [`tools/uploader/tests`](../tools/uploader/tests) | `pytest tools/uploader` |
| **Simulation tests** | The **real bootloader and app images** running in [simavr](https://github.com/buserror/simavr), updated by the **real uploader code** | [`tests/sim`](../tests/sim) | `mise run test-sim` |

```bash
mise run test        # all three layers (builds the firmware first)
mise run test-sim    # only the simulation tests (needs the firmware in build/)
mise run check       # lint and formatting
```

Without mise, see [CONTRIBUTING.md](../CONTRIBUTING.md) for the equivalent commands.

## Simulation tests

The simulator runs the firmware exactly as flashed: the bootloader at `0x7800` (reset vector, as
with `BOOTRST=0`) and the sample app at `0x0000`. The tests then act as the PC: they run
[`avr_sup.uploader`](../tools/uploader/src/avr_sup/uploader.py) against the simulated UART, so
a test exercises the same path as a real update:

```
pytest ──► avr_sup.uploader ──► pipes ──► avr_sim_harness (C, simavr) ──► ATmega328P model
                                  stdin/stdout = UART0                      bootloader + app images
```

[`tests/sim/avr_sim_harness.c`](../tests/sim/avr_sim_harness.c) simulates an ATmega328P at 16 MHz and
connects its UART to stdin/stdout, so it works the same on Linux, macOS and Windows (no pseudo-terminals
or sockets). When the test closes stdin, the harness simulates a little longer and writes two files:

- a **JSON report**: which memory region the CPU executed in and when (bootloader / application), LED
  (PB5) toggle counts and half-periods per phase, UART byte counts, whether the simulation crashed;
- a **flash dump** of the whole 32 KB.

### Scenarios

| Test | What it proves |
|------|----------------|
| `test_boots_into_application_without_update_request` | Without an update request, the bootloader hands over to the app and leaves flash untouched |
| `test_update_replaces_application` | The whole chain works: app receives `CMD_FW_UPDATE` → watchdog reset → bootloader → new image written → new app runs (LED toggles every 100 ms instead of the old pattern). Bootloader section unchanged. |
| `test_image_sizes_around_page_boundaries` (1, 2, 127, 128, 129, 255, 256, 1000 bytes) | Page-by-page writing, odd sizes, and `0xFF` padding of the last page |
| `test_updated_application_can_be_updated_again` | A device can be updated repeatedly (the new app can trigger the bootloader again) |
| `test_largest_image_is_accepted` | A 30 720-byte image (the maximum) is written without touching the boot section |
| `test_oversized_image_is_rejected` | One byte more is NACKed; the old application stays intact |
| `test_corrupted_frame_is_rejected_and_retried` | A bit error in a data frame is detected by the checksum and the uploader's retry fixes it |

To check that the tests are effective, we broke the bootloader on purpose (wrong page increment,
size limit off by one, wrong padding byte); the suite failed each time.

### Running the tests

Requires the firmware (`mise run build`, needs avr-gcc), the pinned simavr (`mise run setup-simavr`) and the
harness (`mise run build-sim`). `mise run test-sim` builds the last two for you. Environment variables:

| Variable | Meaning |
|----------|---------|
| `AVR_SIM_REQUIRED=1` | Missing prerequisites fail the tests instead of skipping them (set by `mise run test-sim` and in CI) |
| `AVR_FIRMWARE_DIR` | Directory with the firmware images (default `build/`) |
| `AVR_SIM_HARNESS` | Path to the harness executable (default `build-sim/avr_sim_harness`) |

In CI, [`dev-setup.yml`](../.github/workflows/dev-setup.yml) builds the firmware once on Linux and runs the
simulation tests on Linux, macOS and Windows against those same images.

### Adding a scenario

1. Start a simulation with `start_sim(idle_ms=…)` (see [`test_bootloader_sim.py`](../tests/sim/test_bootloader_sim.py)).
2. Interact with it: `sim.upload(image)` runs the real uploader; `corrupt_rx_byte=N` flips a bit in
   the Nth byte sent to the MCU.
3. Call `sim.finish()` and assert on `result.regions`, `result.phases`, `result.flash` and `result.crashed`.

### Limits of the simulation

simavr 1.8 does not model two things the bootloader depends on, so the harness emulates them. Both are
properties of simavr's ATmega328 model, not of this project:

- **`BOOTRST` fuse**: the harness starts every reset in the boot section (`0x7800`), which is what the
  fuse does. The fuse bit values themselves are not checked.
- **`IVSEL` (interrupt vector relocation)**: while `MCUCR.IVSEL` is set, the harness redirects interrupts to the
  vector table in the boot section.

Also keep in mind:

- The simulator runs much faster than real time, and the harness delivers one UART byte per 300 µs of simulated time,
  so **baud-rate and real-time behaviour are not tested**. Neither is electrical behaviour.
- After a test uploads random bytes as an "application", that code is executed. simavr prints
  `Invalid Opcode` messages to the harness log; these are expected.
- The fuse values themselves (`write_fuses`) and real flash timing can only be checked on hardware.
