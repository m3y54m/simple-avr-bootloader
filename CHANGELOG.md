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
- `CMakePresets.json`, `.editorconfig`, `ruff.toml`, `CONTRIBUTING.md`.
- Host unit tests for `lib/sup` (`tests/host`) and pytest tests for the Python package.
- CI workflows for host tests, Python lint and tests, clang-format checks, and tagged releases.

### Removed
- Prebuilt `firmware-upload-tool/blinky.bin` (build it with `cmake --build --preset default`).
- `all_clean_build` target (use `cmake --build build --target clean`).
