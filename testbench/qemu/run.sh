#!/usr/bin/env bash
#====================================================
# Project     : RV32IMF 6-Stage Pipelined Processor
# Author      : Agnibha Sarkar
# First Updated: 20-12-2026
#
# Runs random programs on the core and on QEMU and compares all registers.
# x21 holds fcsr and x22 a hash of the data memory, so both are compared too.
# Needs verilator, qemu-riscv32 and riscv64-unknown-elf-as/ld/objcopy.
#
# usage: ./run.sh FIRST_SEED LAST_SEED [JOBS]
# Exit code 0 only if every program matched. Files of failing seeds are kept.
#====================================================
set -euo pipefail
first="$1"; last="$2"; jobs="${3:-4}"
export HERE="$(cd "$(dirname "$0")" && pwd)" WORK="$(mktemp -d)"
src="$HERE/../../source"
verilator --binary --timing -O3 -Wno-fatal -Wno-lint -Wno-style -Wno-MULTIDRIVEN --top-module cosim_tb \
    -Mdir "$WORK/sim" -o sim "$HERE/cosim_tb.v" "$src"/*.v > "$WORK/build.log" 2>&1 || { tail -20 "$WORK/build.log"; exit 1; }

one() {
    local d="$WORK/$1" x=riscv64-unknown-elf- af="-march=rv32imf_zicsr -mabi=ilp32f"
    mkdir -p "$d"; cd "$d"
    { python3 "$HERE/gen.py" "$1" > p.s &&
      ${x}as $af p.s -o c.o && ${x}objcopy -O binary -j .text c.o c.bin && od -An -v -tx1 -w1 c.bin > c.hex &&
      ${x}as $af --defsym QEMU=1 p.s -o q.o && ${x}ld -m elf32lriscv q.o -o q.elf && qemu-riscv32 q.elf > q.out &&
      [ "$(stat -c%s c.bin)" -le 8192 ] && "$WORK/sim/sim" +prog="$d/c.hex" > r.out; } 2> err.log || { echo "ERROR $1 (see $d)"; return 0; }
    python3 - "$1" <<'PY' && rm -rf "$d"
import struct, sys
q = struct.unpack("<64I", open("q.out", "rb").read())
r = dict(l.split()[:2] for l in open("r.out") if l[0] in "xf")
skip = {1, 2, 4, 8, 9, 18}      # addresses, different in the two builds
bad = [(n, r[n], "%08x" % v) for i, v in enumerate(q) for n in ["x%d" % i if i < 32 else "f%d" % (i - 32)]
       if i not in skip and r[n] != "%08x" % v]
o = open("r.out").read()
t = "TIMEOUT" if "TIMEOUT" in o else "ASSERT" if "ASSERT" in o else ""
print("FAIL" if bad or t else "ok", sys.argv[1], t, bad[:5])      # name, core, QEMU
sys.exit(bool(bad or t))
PY
    return 0
}
export -f one
seq "$first" "$last" | xargs -P "$jobs" -I{} bash -c 'one {}' > "$WORK/results.txt"
grep -v '^ok' "$WORK/results.txt" | head -20 || true
total=$((last - first + 1)); ok=$(grep -c '^ok' "$WORK/results.txt" || true)
echo "$ok of $total programs match QEMU"
if [ "$ok" -eq "$total" ]; then rm -rf "$WORK"; else echo "files kept in $WORK"; exit 1; fi
