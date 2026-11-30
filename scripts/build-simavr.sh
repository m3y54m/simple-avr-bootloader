#!/usr/bin/env bash
# Build the pinned simavr release into <repo>/.tools/simavr (Linux, macOS, MSYS2 UCRT64).
#
# simavr publishes no binaries and distro packages are stale (Debian/Ubuntu ship 1.6, which lacks
# fixes this project relies on), so we build the exact commit of the pinned tag once and reuse it.
# Re-running is a no-op unless the pinned commit changed. Set FORCE=1 to rebuild.
set -euo pipefail

SIMAVR_TAG="v1.8"
SIMAVR_COMMIT="f44723e8c42431136d5b4de81f789ded56d7e8fa"
SIMAVR_URL="https://github.com/buserror/simavr.git"

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PREFIX="$ROOT/.tools/simavr"
STAMP="$PREFIX/.commit"

case "$(uname -s)" in
    Linux*) OS=linux ;;
    Darwin*) OS=macos ;;
    MINGW* | MSYS* | CYGWIN*) OS=windows ;;
    *) OS=unknown ;;
esac

SIMAVR_BIN="$PREFIX/bin/simavr"
[ "$OS" = windows ] && SIMAVR_BIN="$PREFIX/bin/simavr.exe"

if [ "${FORCE:-0}" != 1 ] && [ -x "$SIMAVR_BIN" ] && [ "$(cat "$STAMP" 2>/dev/null)" = "$SIMAVR_COMMIT" ]; then
    echo "simavr $SIMAVR_TAG already built in $PREFIX"
    exit 0
fi

die() {
    echo "error: $*" >&2
    exit 1
}

# ---------------------------------------------------------------------------
# Prerequisites
# ---------------------------------------------------------------------------
missing=()
for tool in git make pkg-config; do
    command -v "$tool" >/dev/null 2>&1 || missing+=("$tool")
done
command -v cc >/dev/null 2>&1 || command -v gcc >/dev/null 2>&1 || command -v clang >/dev/null 2>&1 ||
    missing+=("a C compiler")
pkg-config --exists libelf 2>/dev/null || missing+=("libelf (development files)")

if [ ${#missing[@]} -gt 0 ]; then
    echo "error: missing build prerequisites: ${missing[*]}" >&2
    case "$OS" in
        linux)
            echo "  Debian/Ubuntu: sudo apt install build-essential git pkg-config libelf-dev" >&2
            echo "  Fedora:        sudo dnf install gcc make git pkgconf-pkg-config elfutils-libelf-devel" >&2
            echo "  Arch:          sudo pacman -S base-devel git libelf" >&2
            ;;
        macos) echo "  brew install git pkg-config libelf   (and: xcode-select --install)" >&2 ;;
        windows) echo "  Run: powershell -File scripts/run-in-msys2.ps1 scripts/build-simavr.sh (installs these in MSYS2)" >&2 ;;
    esac
    exit 1
fi

if [ "$OS" = macos ]; then
    command -v brew >/dev/null 2>&1 || die "Homebrew is required on macOS (simavr's Makefile looks for libelf there)"
    # simavr's Makefile.common falls back to /usr/local, which is wrong on Apple Silicon.
    export HOMEBREW_PREFIX="${HOMEBREW_PREFIX:-$(brew --prefix)}"
    JOBS="$(sysctl -n hw.ncpu)"
else
    JOBS="$(nproc 2>/dev/null || echo 2)"
fi

# ---------------------------------------------------------------------------
# Fetch the pinned release and verify the exact commit (tags can be moved, commit hashes cannot)
# ---------------------------------------------------------------------------
WORK="$(mktemp -d "${TMPDIR:-/tmp}/simavr-build.XXXXXX")"
trap 'rm -rf "$WORK"' EXIT

echo "Fetching simavr $SIMAVR_TAG ..."
git clone --quiet --depth 1 -c advice.detachedHead=false --branch "$SIMAVR_TAG" "$SIMAVR_URL" "$WORK/simavr"
actual="$(git -C "$WORK/simavr" rev-parse HEAD)"
[ "$actual" = "$SIMAVR_COMMIT" ] || die "tag $SIMAVR_TAG points to $actual, expected $SIMAVR_COMMIT"

# simavr's own Makefile builds with -Werror, which turns new warnings from compilers newer than the
# release (e.g. GCC 16 on MSYS2 flags avr_usb.c) into build failures. Drop it from the pinned sources.
sed -i.bak '/^CFLAGS[[:space:]]*+=[[:space:]]*-Werror[[:space:]]*$/d' "$WORK/simavr/simavr/Makefile"

# ---------------------------------------------------------------------------
# Build and install (simavr's install target uses DESTDIR; PREFIX only feeds rpath and .pc files)
# ---------------------------------------------------------------------------
echo "Building simavr (this takes a minute) ..."
rm -rf "$PREFIX"
mkdir -p "$PREFIX"
make -C "$WORK/simavr" -j"$JOBS" build-simavr RELEASE=1 >"$WORK/build.log" 2>&1 ||
    { tail -n 40 "$WORK/build.log" >&2; die "simavr build failed"; }
make -C "$WORK/simavr" install-simavr RELEASE=1 DESTDIR="$PREFIX" PREFIX="$PREFIX" >>"$WORK/build.log" 2>&1 ||
    { tail -n 40 "$WORK/build.log" >&2; die "simavr install failed"; }

if [ "$OS" = windows ]; then
    # The Makefile installs the executable without its .exe suffix and leaves it depending on the
    # MSYS2 runtime DLLs, so rename it and copy those DLLs next to it to run from any shell.
    [ -f "$PREFIX/bin/simavr" ] && mv "$PREFIX/bin/simavr" "$SIMAVR_BIN"
    ldd "$SIMAVR_BIN" | awk '/\/ucrt64\// { print $3 }' | xargs -r cp -t "$PREFIX/bin/"
fi

# ---------------------------------------------------------------------------
# Verify
# ---------------------------------------------------------------------------
# simavr exits non-zero after --list-cores, and with pipefail `grep -q` closing the pipe early would
# also fail the pipeline, so capture the output first and ignore the exit status.
cores="$("$SIMAVR_BIN" --list-cores || true)"
grep -qw atmega328p <<<"$cores" || die "installed simavr does not support atmega328p"
echo "$SIMAVR_COMMIT" >"$STAMP"
echo "simavr $SIMAVR_TAG installed in $PREFIX"
