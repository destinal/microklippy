#!/bin/sh
# Builds microklippy for the Ingenic X2000E printers (the K1 family, the Nebula Pad, the
# Creator 5): 32-bit little-endian MIPS, hard float (FP-XX), NaN-2008, statically linked
# with musl. The printers' kernels refuse legacy-NaN programs; see docs/architecture/modules.md.
#
# Needs: the pinned nightly Rust with rust-src (rustup component add rust-src --toolchain
# nightly), and zig (it supplies musl, the C compiler and the linker).
#   tools/build-mips.sh [cargo build options]   ->  target/mipsel-nan2008-linux-musl/release/microklippy
set -e
here=$(cd "$(dirname "$0")/.." && pwd)
# the pinned compiler: newer nightlies may refuse the target description or the build-std set
PIN="rustc 1.102.0-nightly (6c709eb42 2026-11-25)"
TOOLCHAIN=${MKL_TOOLCHAIN:-nightly}
have=$(rustup run "$TOOLCHAIN" rustc --version)
if [ "$have" != "$PIN" ]; then
    echo "warning: $TOOLCHAIN is '$have', not the pinned '$PIN'" >&2
fi
# a panic stops the program (the start script restarts it), no unwinding tables
CARGO_PROFILE_RELEASE_PANIC=abort
export CARGO_PROFILE_RELEASE_PANIC
PATH="$here/tools:$PATH"
export PATH
cd "$here"
exec cargo "+$TOOLCHAIN" build --release -p mkl-host \
    -Z build-std=std,panic_abort -Z json-target-spec \
    --target build/mipsel-nan2008-linux-musl.json "$@"
