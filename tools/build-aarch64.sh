#!/bin/sh
# Builds microklippy for 64-bit ARM Linux: a Raspberry Pi 3, 4, 5 or Zero 2 W on a 64-bit
# system, a BigTreeTech CB1, and other aarch64 boards. Statically linked with musl, so it
# doesn't depend on the system's C library and runs on any distribution.
#
# Needs: the pinned nightly Rust with rust-src (as tools/build-mips.sh), and zig (it supplies
# musl, the C compiler and the linker).
#   tools/build-aarch64.sh [cargo build options]  ->  target/aarch64-unknown-linux-musl/release/microklippy
set -e
here=$(cd "$(dirname "$0")/.." && pwd)
# the pinned compiler, the same as the MIPS build's
PIN="rustc 1.102.0-nightly (6c709eb42 2026-11-25)"
TOOLCHAIN=${MKL_TOOLCHAIN:-nightly}
have=$(rustup run "$TOOLCHAIN" rustc --version)
if [ "$have" != "$PIN" ]; then
    echo "warning: $TOOLCHAIN is '$have', not the pinned '$PIN'" >&2
fi
# a panic stops the program (the service restarts it), no unwinding tables
CARGO_PROFILE_RELEASE_PANIC=abort
export CARGO_PROFILE_RELEASE_PANIC
CARGO_TARGET_AARCH64_UNKNOWN_LINUX_MUSL_LINKER=zig-cc-aarch64
export CARGO_TARGET_AARCH64_UNKNOWN_LINUX_MUSL_LINKER
PATH="$here/tools:$PATH"
export PATH
cd "$here"
# std is built here from rust-src (-Z build-std), so no rustup target needs to be installed
exec cargo "+$TOOLCHAIN" build --release -p mkl-host \
    -Z build-std=std,panic_abort --target aarch64-unknown-linux-musl "$@"
