#====================================================
# Project     : RV32IMF 6-Stage Pipelined Processor
# Author      : Agnibha Sarkar
#
# Revision    : v1.0
# First Updated: 21-11-2026
#
# Generates F_ISA_test.s, a self-checking RV32F program for the full core.
# Every test loads its operands through the integer file (li + fmv.w.x),
# executes one F instruction, moves the result back to an integer register
# and compares it with the expected value computed by the C reference model
# (testbench/fp_ref/fpu_ref.c, compiled and passed with --ref).
#
# Result signature: x31 = 0x600D on success, otherwise x31 = number of the
# first failing test (also left in x30). The program ends with the HALT
# word 0xFFFFFFFF.
#
# --rounding generates F_round_test.s instead: add, sub, mul, div and sqrt in
# every rounding mode, taken from rm (with another mode in frm) or from frm.
#
# --fma generates F_fma_test.s: the four fused multiply-adds in every rounding
# mode, set the same way, with flags.
#
# usage: python3 fp_testgen.py --ref ../testbench/fp_ref/fpu_ref -o F_ISA_test.s
#====================================================
import argparse
import random
import struct
import subprocess

# op code (same encoding as FPU.v), mnemonic, result in FP reg?, uses rs2?, uses rm?
OPS = {
    1:  ("fadd.s",   True,  True,  False),
    2:  ("fsub.s",   True,  True,  False),
    3:  ("fmul.s",   True,  True,  False),
    4:  ("fdiv.s",   True,  True,  False),
    5:  ("fsqrt.s",  True,  False, False),
    6:  ("fsgnj.s",  True,  True,  False),
    7:  ("fsgnjn.s", True,  True,  False),
    8:  ("fsgnjx.s", True,  True,  False),
    9:  ("fmin.s",   True,  True,  False),
    10: ("fmax.s",   True,  True,  False),
    11: ("feq.s",    False, True,  False),
    12: ("flt.s",    False, True,  False),
    13: ("fle.s",    False, True,  False),
    14: ("fclass.s", False, False, False),
    15: ("fcvt.w.s", False, False, True),
    16: ("fcvt.wu.s",False, False, True),
    17: ("fcvt.s.w", True,  False, True),
    18: ("fcvt.s.wu",True,  False, True),
    19: ("fmv.x.w",  False, False, False),
    20: ("fmv.w.x",  True,  False, False),
}
FMA = {21: "fmadd.s", 22: "fmsub.s", 23: "fnmsub.s", 24: "fnmadd.s"}
INT_SRC = {17, 18, 20}           # rs1 comes from the integer register file
RM_NAMES = ["rne", "rtz", "rdn", "rup", "rmm"]

f2u = lambda f: struct.unpack("<I", struct.pack("<f", f))[0]

SPECIAL = [0x00000000, 0x80000000, 0x7F800000, 0xFF800000, 0x7FC00000, 0x7F800001,
           0x00000001, 0x807FFFFF, 0x00800000, 0x7F7FFFFF, 0x3F800000, 0xBF800000,
           f2u(0.5), f2u(1.5), f2u(2.5), f2u(-2.5), f2u(3.0), f2u(0.1), f2u(-7.75),
           f2u(2147483520.0), f2u(2147483648.0), f2u(-2147483648.0), f2u(4294967040.0)]
INTS = [0, 1, 0xFFFFFFFF, 0x80000000, 0x7FFFFFFF, 0x01000001, 0x00FFFFFF, 0xFEFFFFFF, 12345, 0xFFFFFF85]

def rand_float(rng):
    k = rng.randrange(6)
    if k == 0: return rng.choice(SPECIAL)
    if k == 1: return (rng.getrandbits(1) << 31) | rng.getrandbits(23)            # subnormal / zero
    if k == 2: return (rng.getrandbits(1) << 31) | ((rng.randrange(120, 160)) << 23) | rng.getrandbits(23)
    return rng.getrandbits(32)

def run_ref(ref, tests):
    inp = "".join(f"{op:x} {rm:x} {A:08x} {B:08x} {C:08x}\n" for op, rm, A, B, C in tests)
    return subprocess.run([ref, "ref"], input=inp, capture_output=True, text=True, check=True).stdout.splitlines()

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ref", required=True, help="path to compiled fpu_ref")
    ap.add_argument("-o", default="F_ISA_test.s")
    ap.add_argument("--per-op", type=int, default=6)
    ap.add_argument("--seed", type=int, default=2026)
    ap.add_argument("--flags", action="store_true", help="also check fflags after every instruction")
    ap.add_argument("--rounding", action="store_true", help="arithmetic operations in every rounding mode, with flags")
    ap.add_argument("--fma", action="store_true", help="fused multiply-adds in every rounding mode, with flags")
    a = ap.parse_args()
    if a.fma: a.rounding = True
    if a.rounding: a.flags = True
    rng = random.Random(a.seed)

    tests = []
    if a.fma:
        for i in range(a.per_op):
            for op in FMA:
                while True:     # addend around the product, results not the same in all modes
                    A, B = rand_float(rng), rand_float(rng)
                    e = (A >> 23 & 255) + (B >> 23 & 255) - 127 + rng.randrange(-26, 27)
                    if not 0 <= e < 255: continue
                    C = (rng.getrandbits(1) << 31) | (e << 23) | rng.getrandbits(23)
                    if len(set(run_ref(a.ref, [(op, rm, A, B, C) for rm in range(5)]))) > 1: break
                tests += [(op, rm, A, B, C) for rm in range(5)]
    elif a.rounding:
        for op in range(1, 6):
            for i in range(a.per_op // 2):
                while True:     # operands whose results are not the same in all modes
                    A, B = rand_float(rng), rand_float(rng)
                    if op == 5: A &= 0x7FFFFFFF
                    if op <= 2: B = (A & 0x7F800000) ^ (rng.randrange(8) << 23) | rng.getrandbits(23) | (rng.getrandbits(1) << 31)
                    r = run_ref(a.ref, [(op, rm, A, B, 0) for rm in range(5)])
                    if len(set(r)) > 1: break
                tests += [(op, rm, A, B, 0) for rm in range(5)]
    else:
      for op, (mn, rd_fp, use_rs2, use_rm) in OPS.items():
        # conversions get 3 operands per rounding mode, mostly non-integers in range
        count = 5 * (a.per_op // 2) if use_rm else a.per_op
        for i in range(count):
            if op in INT_SRC:
                A = rng.choice(INTS) if i < 4 else rng.getrandbits(32)
            elif use_rm and i >= 2:
                A = (rng.getrandbits(1) << 31) | (rng.randrange(125, 152) << 23) | rng.getrandbits(23)
            else:
                A = SPECIAL[(i * 5 + op) % len(SPECIAL)] if i < 2 else rand_float(rng)
            B = rand_float(rng) if use_rs2 else 0
            rm = (i % 5) if use_rm else 0
            tests.append((op, rm, A, B, 0))

    out = run_ref(a.ref, tests)
    assert len(out) == len(tests)

    L = ["# Auto-generated by fp_testgen.py -- self-checking RV32F instruction test",
         "# x31 = 0x600D on pass, else x31 = first failing test number", "",
         ".section .text", ".globl _start", "_start:", "        li    x30, 0", "        li    x31, 0", ""]
    for n, ((op, rm, A, B, C), E) in enumerate(zip(tests, out), 1):
        E, F = E.split()                                   # result, flags
        mn, rd_fp, use_rs2, use_rm = (FMA[op], True, True, True) if op in FMA else OPS[op]
        use_rm |= a.rounding
        dyn = a.rounding and n % 2 == 0                    # mode from frm
        L.append(f"# test {n}: {mn} A={A:08x} B={B:08x}{f' C={C:08x}' if op in FMA else ''} rm={RM_NAMES[rm] if use_rm else '-'}{' (frm)' if dyn else ''} -> {E}")
        L.append(f"        li    x30, {n}")
        L.append(f"        li    t0, 0x{A:08x}")
        L.append(f"        li    t1, 0x{B:08x}")
        if op not in INT_SRC:
            L.append("        fmv.w.x f1, t0")
        L.append("        fmv.w.x f2, t1")
        if op in FMA:
            L.append(f"        li    t6, 0x{C:08x}")
            L.append("        fmv.w.x f4, t6")
        src1 = "t0" if op in INT_SRC else "f1"
        dst = "f3" if rd_fp else "t2"
        if a.rounding:
            L.append(f"        fsrmi {rm if dyn else (rm + 1) % 5}")
        args = [dst, src1] + (["f2"] if use_rs2 else []) + (["f4"] if op in FMA else [])
        ins = f"        {mn:<9} " + ", ".join(args) + (f", {'dyn' if dyn else RM_NAMES[rm]}" if use_rm else "")
        L.append(ins)
        if rd_fp:
            L.append("        fmv.x.w t2, f3")
        L.append(f"        li    t3, 0x{E}")
        L.append("        bne   t2, t3, fail")
        if a.flags:
            L.append("        fsflags t4, x0             # read and clear")
            L.append(f"        li    t5, 0x{F}")
            L.append("        bne   t4, t5, fail")
        L.append("")
    L += ["pass:", "        li    x31, 0x600D", "        j     done",
          "fail:", "        mv    x31, x30",
          "done:", "        .word 0xFFFFFFFF          # HALT", "        .word 0x00000013",
          "        .word 0x00000013", "        .word 0x00000013", ""]
    open(a.o, "w").write("\n".join(L))
    print(f"wrote {a.o}: {len(tests)} tests")

if __name__ == "__main__":
    main()
