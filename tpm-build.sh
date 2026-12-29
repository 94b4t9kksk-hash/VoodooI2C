#!/bin/bash
# Builds VoodooI2CTouchpadMouse.kext. Run from the VoodooI2C checkout with MacKernelSDK cloned there.
set -euo pipefail
SRC="$(cd "$(dirname "$0")" && pwd)"
ROOT="$PWD"
OUT="$ROOT/build/tpm"
KEXT="$OUT/VoodooI2CTouchpadMouse.kext/Contents"
LIB="$ROOT/MacKernelSDK/Library/x86_64"
mkdir -p "$KEXT/MacOS"

FLAGS=(-target x86_64-apple-macos12.0 -mkernel -nostdinc -fno-builtin -Os -Wall
       -DKERNEL -DKERNEL_PRIVATE -DDRIVER_PRIVATE -DAPPLE -DNeXT
       -isystem "$ROOT/MacKernelSDK/Headers"
       -isystem "$(xcrun clang -print-resource-dir)/include"
       -I "$ROOT")

xcrun clang++ "${FLAGS[@]}" -std=gnu++14 -fapple-kext -fno-exceptions -fno-rtti -c "$SRC/tpm.cpp" -o "$OUT/tpm.o"
xcrun clang "${FLAGS[@]}" -c "$SRC/tpm-kmod.c" -o "$OUT/kmod.o"

LIBS=(-lkmodc++ -lkmod)
if [ -f "$LIB/libcc_kext.a" ]; then LIBS+=(-lcc_kext); fi
xcrun clang++ -target x86_64-apple-macos12.0 -nostdlib -Xlinker -kext -L "$LIB" \
    "$OUT/tpm.o" "$OUT/kmod.o" "${LIBS[@]}" -o "$KEXT/MacOS/VoodooI2CTouchpadMouse"

cp "$SRC/tpm-Info.plist" "$KEXT/Info.plist"
plutil -lint "$KEXT/Info.plist"
file "$KEXT/MacOS/VoodooI2CTouchpadMouse"
(cd "$OUT" && zip -qry "$ROOT/build/Build/Products/Release/VoodooI2CTouchpadMouse.zip" VoodooI2CTouchpadMouse.kext)
shasum -a 256 "$ROOT/build/Build/Products/Release/VoodooI2CTouchpadMouse.zip" "$KEXT/MacOS/VoodooI2CTouchpadMouse"
