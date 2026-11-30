# Changelog

All notable changes to this project are documented here.
The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/).

## [Unreleased]

### Changed
- Reorganized the repository: `first-steps/` → `tutorials/`, `firmware-upload-tool/` → `tools/uploader/`,
  `firmware/user-app/` → `firmware/app/`, toolchain moved to `cmake/`.
- The SUP C library and `boot_sync.h` moved to `lib/` as CMake library targets shared by the tutorials and the firmware.
- Board, fuse and memory-map settings are now in `cmake/board-config.cmake` as overridable cache variables.
- CMake targets renamed: `<name>` builds `.elf`/`.hex`/`.bin`/`.map`, `<name>_flash` flashes;
  `firmware_flash`, `write_fuses`, `read_fuses` and `erase_chip` replace the `all_*` targets.
- The Python uploader is now the installable `avr-sup` package (`avr-sup-upload`, `avr-sup-demo`), requires `--file`,
  and the tutorial 03 host script reuses it instead of a separate copy of the protocol.
- README split into per-tutorial READMEs and `docs/` (protocol spec, memory map, FAQ).
- Existing C and Python sources were reformatted (whitespace-only; firmware images are byte-identical).

### Added
- `CMakePresets.json` (`default` and `windows-mingw` presets), `.editorconfig`, `ruff.toml`, `CONTRIBUTING.md`,
  `.vscode/extensions.json` with recommended extensions.
- Host unit tests for `lib/sup` (`tests/host`) and pytest tests for the Python package.
- CI workflows for host tests, Python lint and tests, clang-format checks, and tagged releases.
- `mise.toml` and `mise.lock` (CMake, Python, avrdude) with `bootstrap`, `build`, `test` and `check` tasks, a committed
  `bin/mise` launcher, and `scripts/build-simavr.{sh,ps1}`, which build simavr v1.8 (pinned by commit) from source on
  Linux, macOS and Windows (MSYS2) into `.tools/simavr`.
- `Dev environment` CI workflow that runs the bootstrap on Linux, macOS and Windows.
- Hardware-free bootloader tests (`tests/sim`): a simavr harness (`avr_sim_harness.c`, UART over stdin/stdout, works
  on Linux, macOS and Windows) runs the real bootloader and app images, and pytest drives them with the real
  `avr_sup.uploader`. Scenarios: boot without update, successful update, many image sizes, repeated updates, largest
  and oversized images, and a corrupted frame that is retried. `mise run build-sim` and `mise run test-sim` run them.
- `docs/testing.md` describing the test layers, the simulation and its limits (simavr 1.8 lacks `BOOTRST` and `IVSEL`
  modelling, which the harness emulates).
- CI runs the simulation tests on Linux, macOS and Windows; the firmware is built once on Linux and shared.

### Changed (testing)
- `mise run test` now runs everything, including the simulator tests, and therefore needs the AVR toolchain.
- `scripts/build-simavr.ps1` became `scripts/run-in-msys2.ps1 <script>` so it can also run the harness build.
- The CI workflow `Dev environment` is now `Dev environment and simulation`.

### Fixed
- Python tools CI no longer fails on `ubuntu-latest` (Ubuntu 26.04 has no Python 3.9); the minimum Python is now 3.10.
- Host unit tests no longer enable ASan/UBSan on Windows (MinGW has no runtime for them).
- Tutorial 01 manual build commands now pass `-DF_CPU`, so they reproduce the CMake-built `blinky.bin`.
- Tutorial 02 README code and behavior description now match `main.c` (PROGMEM image, `load_blinky_app()`,
  interrupt vector handling, one LED blink per programmed page).
- Memory map doc: correct bootloader sizes and why the 2 KB boot section is required.

### Removed
- `.vscode/cmake-kits.json` (superseded by `CMakePresets.json`, which VS Code CMake Tools uses automatically).
- Prebuilt `firmware-upload-tool/blinky.bin` (build it with `cmake --build --preset default`).
- `all_clean_build` target (use `cmake --build build --target clean`).
