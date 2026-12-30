#!/bin/sh
# Builds the firmware: build/crimpdeq.elf. With espflash, it also makes the image build/crimpdeq.bin, for the
# address 0x10000, and build/crimpdeq-full.bin, with the bootloader and the partition table, for the address 0.
#
# Blood has no RISC-V target. This compiles to LLVM IR for its closest 32-bit target, WebAssembly, retargets
# the IR to the ESP32-C3, and links it with the radio library and the ROM functions of the chip.
#
# These variables replace the defaults of src/config.blood:
#   DEVICE_NAME            Advertised name, at most 22 bytes. Its last 6 bytes give the BLE address.
#   DEVICE_ID              12 hexadecimal digits.
#   DEVICE_VERSION_NUMBER  At most 18 bytes.
#   MOCK                   1 simulates the load cell and the battery.
#
# EMULATOR=1 builds for tests/emulator/client.py instead, without the radio library.
set -eu
cd "$(dirname "$0")/.."

TOOLS=${TOOLS:-$PWD/.toolchain}
BLOOD=$TOOLS/blood/blood
CLANG=$TOOLS/esp-clang/bin/clang
WIFI=$TOOLS/crates/esp-wifi-sys-esp32c3-0.4.0/libs
ROM=$TOOLS/crates/esp-rom-sys-0.1.6/ld/esp32c3/rom
[ -x "$BLOOD" ] && [ -x "$CLANG" ] && [ -d "$WIFI" ] && [ -d "$ROM" ] || {
    echo "Missing tools: run scripts/setup.sh first" >&2
    exit 1
}

fail() { echo "error: $1" >&2; exit 1; }

# --- Configuration ---

value() { sed -n "s/^pub const $1: str = \"\(.*\)\"$/\1/p" src/config.blood; }
name=${DEVICE_NAME:-$(value DEVICE_NAME)}
id=${DEVICE_ID:-$(value DEVICE_ID)}
version=${DEVICE_VERSION_NUMBER:-$(value DEVICE_VERSION_NUMBER)}
bytes() { printf %s "$1" | wc -c; }
[ "$(bytes "$name")" -le 22 ] && [ -n "$name" ] || fail "DEVICE_NAME must have 1 to 22 bytes"
[ "$(bytes "$version")" -le 18 ] || fail "DEVICE_VERSION_NUMBER must have at most 18 bytes"
printf %s "$id" | grep -Eq '^[0-9A-Fa-f]{12}$' || fail "DEVICE_ID must have 12 hexadecimal digits"
case "$name$version" in *[\"\\{}\&/]*) fail "The name and the version cannot have quotes, braces, slashes or &" ;; esac
case "${MOCK:-0}" in 1 | true) mock=true ;; *) mock=false ;; esac

rm -rf build/stage build/ir build/obj
mkdir -p build/stage build/ir build/obj
cp -R package.blood src build/stage/
rm -f build/stage/src/*_tests.blood
sed -e "s/^\(pub const DEVICE_NAME: str = \).*/\1\"$name\"/" \
    -e "s/^\(pub const DEVICE_ID: str = \).*/\1\"$id\"/" \
    -e "s/^\(pub const DEVICE_VERSION_NUMBER: str = \).*/\1\"$version\"/" \
    -e "s/^\(pub const MOCK: bool = \).*/\1$mock/" src/config.blood >build/stage/src/config.blood

# --- Blood to LLVM IR ---

(cd build/stage && "$BLOOD" build crimpdeq.main --target wasm32-unknown-unknown --emit ir -o ../ir)

# --- IR to objects ---

TARGET="--target=riscv32-esp-elf -march=rv32imc_zicsr_zifencei -mabi=ilp32 -Wno-missing-multilib"
for f in build/ir/*.ll; do
    case "$f" in *entry* | *-rt.ll) continue ;; esac
    out=build/obj/$(basename "$f")
    # Functions named cb_iram_* run from the internal RAM.
    sed -E \
        -e 's/^target datalayout.*/target datalayout = "e-m:e-p:32:32-i64:64-n32-S128"/' \
        -e 's/^target triple.*/target triple = "riscv32-esp-unknown-elf"/' \
        -e 's/"target-cpu"="generic" "target-features"="[^"]*"/"target-cpu"="generic-rv32" "target-features"="+m,+c"/' \
        -e 's/"frame-pointer"="non-leaf" //' \
        -e 's/ thread_local//' \
        -e 's/, align 64/, align 8/' -e 's/ align 64 #/ #/' \
        -e 's/call ptr @llvm.threadlocal.address.p0\(ptr (nonnull )?(align [0-9]+ )?([^)]*)\)/getelementptr i8, ptr \3, i32 0/' \
        -e '/^define .*@cb_iram_/s/(#[0-9]+)/\1 section ".iram1"/' \
        "$f" >"$out"
done
# A failed check of Blood traps, and the trap handler restarts the chip.
{
    grep -h '^target' build/obj/*shard_0.ll | sort -u
    echo 'declare void @llvm.trap()'
    grep -h '^declare hidden void @__blood_trap_' build/obj/*.ll | sort -u |
        sed -E 's/^declare hidden (void @[a-z_]+\([^)]*\)).*/define \1 alwaysinline { call void @llvm.trap() unreachable }/'
} >build/obj/traps.ll
"$CLANG" $TARGET -c shim/start.S -o build/obj/start.o
(cd build/obj && for f in *.ll ../../shim/intrinsics.ll; do
    "$CLANG" $TARGET -Oz -flto -c -Wno-override-module "$f" -o "$(basename "$f" .ll).o"
done)

# --- Link ---

set -- -L "$WIFI" -Wl,--start-group -lbtdm_app -lphy -lbtbb -lcoexist -Wl,--end-group
if [ "${EMULATOR:-0}" = 1 ]; then
    "$CLANG" $TARGET -Os -ffreestanding -w -c tests/emulator/bridge.c -o build/obj/bridge.o
    set --
fi
"$CLANG" $TARGET -nostdlib -Oz -flto -Wl,--gc-sections -Wl,-Map=build/crimpdeq.map \
    build/obj/*.o "$@" \
    -L "$ROM" -T shim/link.ld -T shim/rom.ld -o build/crimpdeq.elf

"$TOOLS/esp-clang/bin/llvm-size" -A build/crimpdeq.elf | awk '$2 > 0 && NR > 2'
if command -v espflash >/dev/null; then
    image() { espflash save-image --chip esp32c3 --flash-size 4mb --partition-table ../partitions.csv "$@"; }
    image build/crimpdeq.elf build/crimpdeq.bin
    image --merge --skip-padding build/crimpdeq.elf build/crimpdeq-full.bin >/dev/null
fi
