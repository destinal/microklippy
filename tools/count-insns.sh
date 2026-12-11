#!/bin/sh
# Counts the instructions mkl-bench executes for each case, under QEMU's user-mode emulator
# (one instruction a translation block, every block logged): planning alone, with step
# generation, with step compression; per step, and the functions they go to.
#
# usage: count-insns.sh QEMU MKL_BENCH_ELF [CASE ...]     (e.g. qemu-riscv32 .../mkl-bench 0 1 4 6)
#
# This file is part of microklippy and may be distributed under the terms of the GNU GPLv3 license.
qemu=$1; elf=$2; shift 2
count() {   # case mode -> "instructions steps" and the top functions on stderr
    "$qemu" -one-insn-per-tb -d exec,nochain -D /dev/stderr "$elf" "$1" "$2" 1 2>&1 >/dev/null |
        awk -v tag="case $1 mode $2" '/^Trace/ { n[$NF]++; t++ }
            END { print t; for (f in n) if (n[f] > t / 50) printf "    %s: %s %.1f%%\n", tag, f, 100 * n[f] / t > "/dev/stderr" }'
}
for c in "$@"; do
    steps=$("$qemu" "$elf" "$c" 1 1 | sed 's/.* steps \([0-9]*\).*/\1/')
    i0=$(count "$c" 0); i1=$(count "$c" 1); i2=$(count "$c" 2)
    echo "case $c: steps $steps, solver $(( (i1 - i0) / steps )) instructions a step, compressor $(( (i2 - i1) / steps )) a step (planning $i0)"
done
