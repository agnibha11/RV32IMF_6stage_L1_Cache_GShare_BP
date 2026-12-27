# ============================================================
# F_hazard_test.s  --  RV32F pipeline integration test
# Project : RV32IMF 6-Stage Pipelined Processor
# First Updated: 21-11-2026
#
# Self-checking: x30 = current check number,
#   x31 = 0x600D on pass, else x31 = number of the first failing check.
#
# Exercises the parts of the F integration that a per-instruction test
# cannot: integer/FP register aliasing in the forwarding network, f0,
# EX/MEM, MEM/WB and WB->ID forwarding of FP values, the FLW load-use
# interlock, store-data forwarding for FSW (EX and MEM stage), FP results
# feeding integer branches/addresses, squashing of wrong-path FP
# instructions, a loop with FP work in flight, and D-cache dirty
# evictions carrying FP data. Checks 16-24 do the same for the third
# operand of the fused multiply-add instructions.
#
# Data map: A = 0x100 (D-cache index 8), B = 0x500 (index 8, other tag)
# ============================================================

.section .text
.globl _start

_start:
        li    x30, 0
        li    x31, 0
        li    a0, 0x100
        li    a1, 0x500

# ---- 1: an integer write to x5 must NOT be forwarded into a read of f5
        li    x30, 1
        li    t0, 0x40400000        # 3.0
        fmv.w.x f5, t0
        addi  x5, x0, 0x123         # same index, integer file
        fadd.s f6, f5, f5           # 6.0
        fmv.x.w t1, f6
        li    t2, 0x40c00000
        bne   t1, t2, fail

# ---- 2: an FP write to f7 must NOT be forwarded into a read of x7
        li    x30, 2
        addi  x7, x0, 100
        fadd.s f7, f5, f5
        addi  t1, x7, 1             # 101
        li    t2, 101
        bne   t1, t2, fail

# ---- 3: f0 is a normal register (not hardwired) and is forwarded
        li    x30, 3
        li    t0, 0x3fc00000        # 1.5
        fmv.w.x f0, t0
        fmul.s f1, f0, f0           # 2.25, f0 forwarded EX/MEM -> EX
        fmv.x.w t1, f1
        li    t2, 0x40100000
        bne   t1, t2, fail

# ---- 4: EX/MEM, MEM/WB and WB->ID forwarding of FP results
        li    x30, 4
        fadd.s f2, f1, f1           # 4.5
        fadd.s f3, f2, f2           # 9.0   (f2 from EX/MEM)
        nop
        fsub.s f4, f3, f2           # 4.5   (f3 from MEM/WB, f2 via WB->ID)
        fmv.x.w t1, f4
        li    t2, 0x40900000
        bne   t1, t2, fail

# ---- 5: FSW store data forwarded from the FP op right before it
        li    x30, 5
        fadd.s f8, f3, f3           # 18.0
        fsw   f8, 0(a0)
        lw    t1, 0(a0)
        li    t2, 0x41900000
        bne   t1, t2, fail

# ---- 6: FLW -> FP use (load-use bubble)
        li    x30, 6
        flw   f9, 0(a0)             # 18.0
        fadd.s f10, f9, f9          # 36.0
        fmv.x.w t1, f10
        li    t2, 0x42100000
        bne   t1, t2, fail

# ---- 7: FLW -> FSW of the same register (store data forwarded in MEM)
        li    x30, 7
        flw   f11, 0(a0)
        fsw   f11, 4(a0)
        lw    t1, 4(a0)
        li    t2, 0x41900000
        bne   t1, t2, fail

# ---- 8: FP compare feeding a branch; FP-unit write to x0 is discarded
        li    x30, 8
        flt.s t1, f4, f3            # 4.5 < 9.0 -> 1
        beq   t1, x0, fail
        feq.s x0, f3, f3            # would write 1, x0 must stay 0
        add   t1, x0, x0
        bne   t1, x0, fail

# ---- 9: FCVT.W.S result used directly as a store address
        li    x30, 9
        li    t0, 0x43800000        # 256.0
        fmv.w.x f12, t0
        fcvt.w.s t1, f12, rtz       # 256 = 0x100
        sw    t1, 8(t1)             # mem[0x108] = 256
        lw    t2, 0x108(x0)
        li    t3, 256
        bne   t2, t3, fail

# ---- 10: wrong-path FP instructions after a taken branch are squashed
        li    x30, 10
        li    t0, 0x3f800000        # 1.0
        fmv.w.x f13, t0
        beq   x0, x0, 1f
        fadd.s f13, f13, f13        # wrong path
        fsw   f13, 12(a0)           # wrong path
        flw   f13, 0(a0)            # wrong path
1:
        fmv.x.w t1, f13
        li    t2, 0x3f800000
        bne   t1, t2, fail
        lw    t1, 12(a0)            # never stored -> 0
        bne   t1, x0, fail

# ---- 11: loop: sum(i) and sum(i*i) for i = 1..10 in single precision
        li    x30, 11
        fmv.w.x f14, x0
        fmv.w.x f15, x0
        li    t0, 1
        li    t1, 11
loop:
        fcvt.s.w f16, t0
        fadd.s f14, f14, f16
        fmul.s f17, f16, f16
        fadd.s f15, f15, f17
        addi  t0, t0, 1
        blt   t0, t1, loop
        fmv.x.w t2, f14
        li    t3, 0x425c0000        # 55.0
        bne   t2, t3, fail
        fcvt.wu.s t2, f15
        li    t3, 385
        bne   t2, t3, fail

# ---- 12: D-cache dirty eviction / refill carrying FP data
        li    x30, 12
        li    t0, 0x40f00000        # 7.5
        fmv.w.x f18, t0
        fsw   f18, 16(a0)           # 0x110 : line 8 dirty
        fsw   f3, 16(a1)            # 0x510 : same index -> evicts 0x100 line
        flw   f19, 16(a0)           # miss, refill from DRAM -> 7.5
        flw   f20, 16(a1)           # miss again -> 9.0
        fadd.s f21, f19, f20        # 16.5 straight after a missing load
        fmv.x.w t1, f21
        li    t2, 0x41840000
        bne   t1, t2, fail

# ---- 13: sign injection keeps NaN payloads, arithmetic canonicalises them
        li    x30, 13
        li    t0, 0x7f812345        # signalling NaN
        fmv.w.x f22, t0
        fsgnjn.s f23, f22, f22
        fmv.x.w t1, f23
        li    t2, 0xff812345
        bne   t1, t2, fail
        fadd.s f24, f22, f5
        fmv.x.w t1, f24
        li    t2, 0x7fc00000
        bne   t1, t2, fail

# ---- 14: back-to-back sqrt -> div dependency
        li    x30, 14
        fsqrt.s f25, f3             # 3.0
        fdiv.s f26, f3, f25         # 3.0
        fmv.x.w t1, f26
        li    t2, 0x40400000
        bne   t1, t2, fail

# ---- 15: int -> FP -> int chain with no gaps
        li    x30, 15
        addi  t0, x0, -7
        fcvt.s.w f27, t0            # -7.0
        fcvt.w.s t1, f27            # -7
        addi  t1, t1, 7
        bne   t1, x0, fail

# ---- 16: fused multiply-add rounds once: (1+2^-23)^2 - (1+2^-22) = 2^-46
        li    x30, 16
        li    t0, 0x3f800001
        fmv.w.x f1, t0
        li    t0, 0x3f800002
        fmv.w.x f2, t0
        fmsub.s f3, f1, f1, f2
        fmv.x.w t1, f3
        li    t2, 0x28800000
        bne   t1, t2, fail

# ---- 17: rs3 from EX/MEM, MEM/WB, WB->ID and the register file
        li    x30, 17
        li    t0, 0x40000000        # 2.0
        fmv.w.x f1, t0
        li    t0, 0x40400000        # 3.0
        fmv.w.x f2, t0
        fmv.w.x f28, x0
        nop
        nop
        nop
        fadd.s f28, f1, f1          # 4.0
        fmadd.s f3, f1, f2, f28     # 10.0  (EX/MEM)
        fadd.s f28, f2, f2          # 6.0
        nop
        fmadd.s f4, f1, f2, f28     # 12.0  (MEM/WB)
        fadd.s f28, f1, f2          # 5.0
        nop
        nop
        fmadd.s f5, f1, f2, f28     # 11.0  (WB->ID)
        nop
        nop
        nop
        fmadd.s f6, f1, f2, f28     # 11.0  (register file)
        fmadd.s f7, f3, f4, f5      # 131.0
        fadd.s f7, f7, f6           # 142.0
        fcvt.w.s t1, f7
        li    t2, 142
        bne   t1, t2, fail

# ---- 18: all three operands forwarded from different stages, newest value wins
        li    x30, 18
        fmv.w.x f10, x0
        fadd.s f10, f1, f1          # 4.0   (WB->ID)
        fadd.s f11, f2, f2          # 6.0   (MEM/WB)
        fadd.s f12, f1, f2          # 5.0   (EX/MEM)
        fnmadd.s f13, f12, f11, f10 # -(5*6) - 4 = -34
        fadd.s f10, f13, f13        # -68
        fadd.s f10, f1, f1          # 4.0
        fnmsub.s f13, f1, f2, f10   # -(2*3) + 4 = -2
        fcvt.w.s t1, f13
        li    t2, -2
        bne   t1, t2, fail

# ---- 19: an integer write to x28 must NOT be forwarded into rs3 = f28
        li    x30, 19
        addi  x28, x0, 0x123
        fmadd.s f3, f1, f2, f28     # 2*3 + 5 = 11
        fcvt.w.s t1, f3
        li    t2, 11
        bne   t1, t2, fail

# ---- 20: f0 as rs3 is forwarded
        li    x30, 20
        fadd.s f0, f1, f1           # 4.0
        fmsub.s f3, f1, f2, f0      # 2
        fcvt.w.s t1, f3
        li    t2, 2
        bne   t1, t2, fail

# ---- 21: FLW -> rs3 (load-use bubble), cache hit, then miss and dirty eviction
        li    x30, 21
        fsw   f1, 20(a0)            # 2.0
        flw   f29, 20(a0)
        fmadd.s f3, f1, f2, f29     # 8.0
        fsw   f2, 20(a1)            # 3.0, evicts line A
        flw   f29, 20(a0)           # miss
        fmadd.s f4, f1, f2, f29     # 8.0
        fadd.s f29, f1, f1          # 4.0, forwarded while the next load misses
        flw   f30, 20(a1)           # miss
        fmadd.s f5, f1, f2, f29     # 10.0
        fmadd.s f6, f3, f4, f5      # 74.0
        fmadd.s f6, f30, f1, f6     # 80.0
        fcvt.w.s t1, f6
        li    t2, 80
        bne   t1, t2, fail

# ---- 22: wrong-path fused multiply-add is squashed and sets no flags
        li    x30, 22
        fsflags x0
        li    t0, 0x7f7fffff
        fmv.w.x f14, t0
        fmv.w.x f15, t0
        beq   x0, x0, 1f
        fmadd.s f15, f14, f14, f14  # wrong path, would overflow
        fnmadd.s f15, f14, f14, f14
1:
        fmv.x.w t1, f15
        bne   t1, t0, fail
        frflags t1
        bne   t1, x0, fail

# ---- 23: dot product, every fused multiply-add uses the previous result
        li    x30, 23
        fmv.w.x f16, x0
        li    t0, 1
        li    t1, 21
2:
        fcvt.s.w f17, t0
        fmadd.s f16, f17, f17, f16
        addi  t0, t0, 1
        blt   t0, t1, 2b
        fcvt.w.s t2, f16
        li    t3, 2870              # 1 + 4 + ... + 400
        bne   t2, t3, fail

# ---- 24: rd = rs1 = rs2 = rs3, back to back
        li    x30, 24
        fadd.s f18, f1, f1          # 4
        fmadd.s f18, f18, f18, f18  # 20
        fmsub.s f18, f18, f18, f18  # 380
        fcvt.w.s t1, f18
        li    t2, 380
        bne   t1, t2, fail

pass:
        li    x31, 0x600D
        j     done
fail:
        mv    x31, x30
done:
        .word 0xFFFFFFFF            # HALT
        .word 0x00000013
        .word 0x00000013
        .word 0x00000013
