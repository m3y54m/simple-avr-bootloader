"""Check that all tracked C sources and headers follow .clang-format (works on every OS)."""

import subprocess
import sys

files = subprocess.run(
    ["git", "ls-files", "*.c", "*.h"], check=True, capture_output=True, text=True
).stdout.split()
sys.exit(subprocess.call(["clang-format", "--dry-run", "--Werror", *files]))
