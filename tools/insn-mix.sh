#!/bin/sh
# The dynamic instruction mix of one mkl-bench case (generation and compression, less the
# planning): how many of each kind of instruction ran, from QEMU's log of every executed
# instruction joined with the program's disassembly (llvm-objdump).
#
# usage: insn-mix.sh QEMU MKL_BENCH_ELF CASE        (the counts are for the whole case, all steps)
#
# This file is part of microklippy and may be distributed under the terms of the GNU GPLv3 license.
qemu=$1; elf=$2; case=$3
tmp=${TMPDIR:-/tmp}/insn-mix.$$
pcs() {   # mode -> "pc count" lines
    "$qemu" -one-insn-per-tb -d exec,nochain -D /dev/stderr "$elf" "$case" "$1" 1 2>&1 >/dev/null |
        awk '/^Trace/ { split($4, f, "/"); n[f[2]]++ } END { for (p in n) print p, n[p] }'
}
pcs 0 > $tmp.0; pcs 2 > $tmp.2
llvm-objdump -d --no-show-raw-insn "$elf" | awk '/^ *[0-9a-f]+:/ { sub(":", "", $1); print $1, $2 }' > $tmp.asm
awk -v A=$tmp.asm -v Z=$tmp.0 '
    BEGIN { while ((getline l < A) > 0) { split(l, w, " "); op[sprintf("%x", strtonum("0x" w[1]))] = w[2] }
            while ((getline l < Z) > 0) { split(l, w, " "); base[sprintf("%x", strtonum("0x" w[1]))] = w[2] } }
    { pc = sprintf("%x", strtonum("0x" $1)); n = $2 - base[pc]; if (n <= 0) next
      o = op[pc]; if (o == "") o = "?"; k[o] += n; t += n }
    END { for (o in k) printf "%10d %5.1f%% %s\n", k[o], 100 * k[o] / t, o; printf "%10d total\n", t }' $tmp.2 | sort -rn
rm -f $tmp.*
