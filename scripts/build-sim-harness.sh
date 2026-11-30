#!/usr/bin/env bash
# Build the simavr-based test harness (tests/sim/avr_sim_harness.c) into build-sim/.
# Requires the pinned simavr from scripts/build-simavr.sh (see `mise run setup-simavr`).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SIMAVR="$ROOT/.tools/simavr"
OUT="$ROOT/build-sim"

case "$(uname -s)" in
    MINGW* | MSYS* | CYGWIN*) EXE=.exe WINDOWS=1 ;;
    *) EXE= WINDOWS=0 ;;
esac

[ -f "$SIMAVR/lib/libsimavr.a" ] || { echo "error: simavr not found in $SIMAVR (run: mise run setup-simavr)" >&2; exit 1; }
pkg-config --exists libelf || { echo "error: libelf development files not found (see README prerequisites)" >&2; exit 1; }

mkdir -p "$OUT"
libs=(-lm -lpthread)
[ "$WINDOWS" = 1 ] && libs+=(-lws2_32)

# shellcheck disable=SC2046  # pkg-config output is meant to be word-split
"${CC:-cc}" -std=gnu99 -O2 -Wall -Wextra \
    -I"$SIMAVR/include/simavr" -I"$SIMAVR/include" \
    "$ROOT/tests/sim/avr_sim_harness.c" "$SIMAVR/lib/libsimavr.a" \
    $(pkg-config --cflags --libs libelf) "${libs[@]}" \
    -o "$OUT/avr_sim_harness$EXE"

if [ "$WINDOWS" = 1 ]; then
    # Make the executable runnable from any shell by copying the MSYS2 runtime DLLs next to it.
    ldd "$OUT/avr_sim_harness$EXE" | awk '/\/ucrt64\// { print $3 }' | xargs -r cp -t "$OUT/"
fi

echo "built $OUT/avr_sim_harness$EXE"
