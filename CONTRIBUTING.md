# Contributing

Thanks for helping improve this tutorial! Please keep changes small and focused.

## Project conventions

- **C code** follows [`.clang-format`](.clang-format). Run `clang-format -i <files>` before committing;
  CI checks this with `clang-format --dry-run --Werror`.
- **Python code** is linted and formatted with [ruff](https://docs.astral.sh/ruff/) using [`ruff.toml`](ruff.toml).
- **Hardware settings** (MCU, clock, baud, fuses, addresses) belong in
  [`cmake/board-config.cmake`](cmake/board-config.cmake), not in individual `CMakeLists.txt` or source files.
- **New firmware images** use `avr_add_executable()` from [`cmake/avr-helpers.cmake`](cmake/avr-helpers.cmake)
  so they get `.hex`/`.bin`/`.map` output and a `<name>_flash` target automatically.
- **Code shared by several images** goes in `lib/<name>/` with `include/` and `src/` folders and its own CMake target.
- **Protocol changes** must update [`docs/protocol.md`](docs/protocol.md), the C library (`lib/sup`), the Python
  package (`tools/uploader`), and the tests on both sides.
- **Bootloader or app changes** need a matching scenario in [`tests/sim`](tests/sim) when they change behavior
  (the simulation tests run the real firmware images; see [docs/testing.md](docs/testing.md)).
- Do not commit build outputs (`*.hex`, `*.bin`, `*.elf`); CI publishes them as artifacts and on releases.

## Before opening a pull request

With [mise](README.md#developer-setup-with-mise-optional-but-recommended): `mise run bootstrap` once, then
`mise run test && mise run check` (`test` builds the firmware and also runs the simulator tests). Without mise:

```bash
cmake --preset default && cmake --build --preset default
cmake -S tests/host -B build-host-tests && cmake --build build-host-tests && ctest --test-dir build-host-tests
pip install -e "tools/uploader[dev]" && pytest tools/uploader && ruff check . && ruff format --check .
scripts/build-simavr.sh && scripts/build-sim-harness.sh && AVR_SIM_REQUIRED=1 pytest tests/sim   # simulator tests
```

## Dev tools

- Tool versions live in [`mise.toml`](mise.toml) and are locked with checksums in [`mise.lock`](mise.lock). After
  changing a version run `mise lock --platform linux-x64,linux-arm64,macos-x64,macos-arm64,windows-x64` and commit both.
- simavr is pinned by tag **and** commit hash in [`scripts/build-simavr.sh`](scripts/build-simavr.sh); update both
  together. The `Dev environment and simulation` workflow builds it on Linux, macOS and Windows and runs the
  simulation tests there.
- The AVR compiler is intentionally not pinned in mise (see the README), so CI and docs keep matching.

## Releases

Push a tag such as `v1.1.0`. The release workflow builds all images and attaches the `.hex`/`.bin`
files to a GitHub Release. Add the changes to [CHANGELOG.md](CHANGELOG.md) first.
