#!/bin/bash
# Builds the PS3 app inside WSL. From Windows: wsl -d Ubuntu -- bash ps3/build.sh
set -e
cd "$(dirname "$0")"
export PS3DEV="${PS3DEV:-$HOME/ps3dev}"
export PSL1GHT="${PSL1GHT:-$PS3DEV}"
export PATH="$PATH:$PS3DEV/bin:$PS3DEV/ppu/bin:$PS3DEV/spu/bin"
[ -x "$PS3DEV/ppu/bin/ppu-gcc" ] || { echo "No PS3 toolchain in $PS3DEV" >&2; exit 1; }
command -v make >/dev/null || { echo "make is missing: sudo apt install make" >&2; exit 1; }
exec make "$@"
