#!/bin/sh
# Downloads the tools of the build to .toolchain, about 600 MB: the Blood compiler, Espressif's clang, and two
# crates of esp-rs, for the BLE controller library and the ROM functions of the ESP32-C3. Every file has a fixed
# version and SHA-256, and nothing is installed outside .toolchain. Tools that are already there are kept.
set -eu
cd "$(dirname "$0")/.."

BLOOD=0.0.21
CLANG=esp-22.1.4_20260825

case "$(uname -s)-$(uname -m)" in
Darwin-arm64)
    blood=macos-arm64 blood_sum=6e9ab48ee402bbec2d22ac5fcf414ab01d2fe5faec5a52c6204df1d299245f5a
    clang=aarch64-apple-darwin clang_sum=2644010ec3da4a2db653dda99260c2a39d93625452e3bfb9e9b26c035b23e43c ;;
Linux-x86_64)
    blood=linux-x86_64 blood_sum=d04da5052614a835d88a8b8f8e6a49d1a0351bdb8d20b0428f71d397247ab53c
    clang=x86_64-linux-gnu clang_sum=4700ed4eb331d70d2e8b0846a233b299f43f958d2ab824ce886764d8bd6eb0a1 ;;
Linux-aarch64 | Linux-arm64)
    blood=linux-arm64 blood_sum=6b64e1616218c160e4d42788cf559bff881f454b457e60e7df96f60ffa298870
    clang=aarch64-linux-gnu clang_sum=f194646d7bda2ddcdb2e016421a34177bf0eb115b5379256f4f3aa01f623cdf7 ;;
*)
    echo "There is no Blood compiler for $(uname -s) $(uname -m)" >&2
    exit 1 ;;
esac

tools=${TOOLS:-$PWD/.toolchain}
mkdir -p "$tools/crates"
tmp=$(mktemp -d "$tools/tmp.XXXXXX")
trap 'rm -rf "$tmp"' EXIT

sha256() { if command -v sha256sum >/dev/null; then sha256sum "$1"; else shasum -a 256 "$1"; fi | cut -d ' ' -f 1; }

# get DIRECTORY URL SHA256: downloads and unpacks an archive.
get() {
    [ ! -e "$tools/$1" ] || return 0
    echo "Downloading $2"
    curl -fL --proto '=https' --progress-bar -o "$tmp/archive" "$2"
    [ "$(sha256 "$tmp/archive")" = "$3" ] || { echo "Wrong SHA-256: $2" >&2; exit 1; }
    mkdir "$tmp/x"
    tar -xf "$tmp/archive" -C "$tmp/x"
    # Most archives have one top directory.
    set -- "$1" "$tmp/x"/*
    if [ $# = 2 ] && [ -d "$2" ]; then mv "$2" "$tools/$1"; else mv "$tmp/x" "$tools/$1"; fi
    rm -rf "$tmp/x" "$tmp/archive"
}

get blood "https://github.com/anomalyco/blood/releases/download/v$BLOOD/blood-$BLOOD-$blood.tar.gz" $blood_sum
get esp-clang "https://github.com/espressif/llvm-project/releases/download/$CLANG/clang-$CLANG-$clang.tar.xz" $clang_sum
get crates/esp-wifi-sys-esp32c3-0.4.0 https://static.crates.io/crates/esp-wifi-sys-esp32c3/esp-wifi-sys-esp32c3-0.4.0.crate \
    9112036155ad7cb2901f58733f1256f4850a33e7b96b8e04f981562ef706d13b
get crates/esp-rom-sys-0.1.6 https://static.crates.io/crates/esp-rom-sys/esp-rom-sys-0.1.6.crate \
    42cdf84a2235074b9a03b9effd92d86f71cd6585991d96694f6f2b6f937a6d0b

"$tools/blood/blood" -V
command -v espflash >/dev/null || echo "espflash is missing. It makes the images: cargo install espflash --locked"
