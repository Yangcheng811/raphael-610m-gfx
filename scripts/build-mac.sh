#!/bin/bash
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SRC="$ROOT/src/RembrandtGfx"

if [ -z "${LILU:-}" ]; then
  if [ -d "$ROOT/../Lilu/Lilu" ]; then
    LILU="$ROOT/../Lilu/Lilu"
  elif [ -d "$ROOT/src/Lilu/Lilu" ]; then
    LILU="$ROOT/src/Lilu/Lilu"
  else
    LILU="$ROOT/src/Lilu-1.7.2/Lilu"
  fi
fi

if [ -z "${MKSDK:-}" ]; then
  if [ -d "$ROOT/../MacKernelSDK" ]; then
    MKSDK="$ROOT/../MacKernelSDK"
  else
    MKSDK="$ROOT/src/MacKernelSDK"
  fi
fi

if [ ! -d "$LILU" ] || [ ! -d "$MKSDK" ]; then
  echo "Missing LILU ($LILU) or MKSDK ($MKSDK). Set LILU=... and MKSDK=... env vars." >&2
  exit 1
fi

RES="$(clang -print-resource-dir)"
OUT="${OUT:-$ROOT/build/mac}"
OBJ="$OUT/obj"

rm -rf "$OUT"
mkdir -p "$OBJ" "$OUT/RembrandtGfx.kext/Contents/MacOS"

KFLAGS="-arch x86_64 -mmacosx-version-min=10.15 -mkernel -nostdinc -fno-builtin -fno-common -mno-red-zone -fno-stack-protector -O2 -fno-asynchronous-unwind-tables -DKERNEL -DKERNEL_PRIVATE -DDRIVER_PRIVATE -DAPPLE -DNeXT -isystem $RES/include -I$MKSDK/Headers -I$LILU"
CXXFLAGS="$KFLAGS -std=gnu++17 -fapple-kext -nostdinc++ -fno-rtti -fno-exceptions -fno-use-cxa-atexit -mllvm -disable-atexit-based-global-dtor-lowering -DPRODUCT_NAME=RembrandtGfx -DMODULE_VERSION=0.1.0 -Wno-deprecated-declarations -Wno-inconsistent-missing-override"

cd "$SRC"
for f in kern_start mmio smu golden dmub display firmware probe vmwatch sleep usb4 umdpatch disklog vramcrc nvcopy; do
  echo "CXX $f.cpp"
  clang++ $CXXFLAGS -c "$f.cpp" -o "$OBJ/$f.o"
done

echo "CXX plugin_start.cpp"
clang++ $CXXFLAGS -c "$LILU/Library/plugin_start.cpp" -o "$OBJ/plugin_start.o"

echo "AS  fw.s"
clang -arch x86_64 -mmacosx-version-min=10.15 -c fw.s -o "$OBJ/fw.o"

echo "CC  info.c"
clang $KFLAGS -std=gnu11 -c info.c -o "$OBJ/info.o"

echo "LD  RembrandtGfx"
clang++ -arch x86_64 -mmacosx-version-min=10.15 -nostdlib -Xlinker -kext -Xlinker -export_dynamic \
  "$OBJ"/*.o "$MKSDK/Library/x86_64/libkmod.a" "$RES/lib/darwin/libclang_rt.cc_kext.a" \
  -o "$OUT/RembrandtGfx.kext/Contents/MacOS/RembrandtGfx" 2>&1 | grep -v 'was built for newer' >&2 || true

cp Info.plist "$OUT/RembrandtGfx.kext/Contents/Info.plist"

otool -hv "$OUT/RembrandtGfx.kext/Contents/MacOS/RembrandtGfx" | grep -q KEXTBUNDLE
nm "$OUT/RembrandtGfx.kext/Contents/MacOS/RembrandtGfx" | grep -q ' _kmod_info$'
echo "=== BUILD SUCCESS ==="
ls -lh "$OUT/RembrandtGfx.kext/Contents/MacOS/RembrandtGfx"
shasum -a 256 "$OUT/RembrandtGfx.kext/Contents/MacOS/RembrandtGfx"
