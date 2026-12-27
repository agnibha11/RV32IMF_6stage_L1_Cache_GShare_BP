#!/usr/bin/env bash
#====================================================
# Project     : RV32IMF 6-Stage Pipelined Processor
# Author      : Agnibha Sarkar
# First Updated: 21-11-2026
#
# Assemble an RV32IMF program into the two memory-image formats used here:
#   <name>.dat        one 32-bit instruction word per line (0xXXXXXXXX)
#   split_<name>.dat  one byte per line, little endian ($readmemh for InstrMem)
# Needs riscv64-unknown-elf-as / objcopy (Ubuntu: binutils-riscv64-unknown-elf)
#
# usage: ./build_program.sh F_ISA_test.s
#====================================================
set -euo pipefail
src="$1"; name="$(basename "${src%.s}")"; dir="$(cd "$(dirname "$src")" && pwd)"
tmp="$(mktemp -d)"; trap 'rm -rf "$tmp"' EXIT
riscv64-unknown-elf-as -march=rv32imf_zicsr -mabi=ilp32f -o "$tmp/$name.o" "$src"
riscv64-unknown-elf-objcopy -O binary -j .text "$tmp/$name.o" "$tmp/$name.bin"
python3 - "$tmp/$name.bin" "$dir/$name.dat" <<'PY'
import sys, struct
b = open(sys.argv[1], "rb").read()
with open(sys.argv[2], "w") as f:
    for i in range(0, len(b), 4):
        f.write("0x%08x\n" % struct.unpack("<I", b[i:i+4].ljust(4, b"\0"))[0])
PY
python3 "$(dirname "$0")/splitter.py" "$dir/$name.dat" "$dir/split_$name.dat"
echo "built $dir/$name.dat ($(wc -l < "$dir/$name.dat") words) and split_$name.dat"
