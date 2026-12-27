# ============================================================
# F_CSR_test.s  --  Zicsr, fcsr and fflags pipeline test
# Project : RV32IMF 6-Stage Pipelined Processor
# Author  : Agnibha Sarkar
# First Updated: 20-12-2026
#
# Self-checking: x31 = 0x600D on pass, else the failing check number.
# fflags = {NV, DZ, OF, UF, NX}
# ============================================================

.macro CHECK reg, val
        li    t6, \val
        bne   \reg, t6, fail
.endm

.section .text
.globl _start

_start:
        li    x31, 0
        li    a0, 0x400
        li    a1, 0x800
        li    t0, 0x3f800000        # 1.0
        fmv.w.x f1, t0
        li    t0, 0x40400000        # 3.0
        fmv.w.x f3, t0
        fmv.w.x f0, x0
        li    t0, 0x40200000        # 2.5
        fmv.w.x f2, t0

# ---- 1: reset value, write with forwarded rs1, read forwarded to next
        li    x30, 1
        csrr  t1, fcsr
        CHECK t1, 0
        li    t0, 0x5a
        csrw  fcsr, t0
        csrr  t1, fcsr
        addi  t2, t1, 1
        CHECK t2, 0x5b

# ---- 2: frm and fflags are the two fields of fcsr
        li    x30, 2
        csrr  t1, frm
        CHECK t1, 2
        csrr  t1, fflags
        CHECK t1, 0x1a
        csrwi frm, 1
        csrr  t1, fcsr
        CHECK t1, 0x3a

# ---- 3: upper bits are not writable
        li    x30, 3
        li    t0, -1
        csrw  fcsr, t0
        csrr  t1, fcsr
        CHECK t1, 0xff

# ---- 4: set / clear, old value returned, rs1 = x0 only reads
        li    x30, 4
        csrwi fcsr, 0x11
        li    t0, 0x0c
        csrrs t1, fflags, t0
        CHECK t1, 0x11
        csrrc t1, fflags, t0
        CHECK t1, 0x1d
        csrrs t1, fflags, x0
        CHECK t1, 0x11

# ---- 5: immediate = 5 must not be replaced by a forwarded x5 (t0)
        li    x30, 5
        addi  x5, x0, 0x1f
        csrrwi t1, fflags, 5
        csrrsi t2, fflags, 2
        csrrci t3, fflags, 4
        csrr  t4, fflags
        CHECK t1, 0x11
        CHECK t2, 5
        CHECK t3, 7
        CHECK t4, 3

# ---- 6: flags of the FP instruction right before the read
        li    x30, 6
        csrwi fflags, 0
        fdiv.s f4, f1, f0           # DZ
        csrrw t1, fflags, x0
        fdiv.s f4, f1, f3           # NX
        csrrw t2, fflags, x0
        fadd.s f4, f1, f1           # exact
        csrrw t3, fflags, x0
        CHECK t1, 8
        CHECK t2, 1
        CHECK t3, 0

# ---- 7: flags are sticky
        li    x30, 7
        fdiv.s f4, f1, f0
        fdiv.s f5, f0, f0           # NV
        fdiv.s f6, f1, f3
        fadd.s f7, f1, f1
        fsflags t1, x0
        CHECK t1, 0x19

# ---- 8: a new frm is used by the very next instruction (rm = dyn)
        li    x30, 8
        csrwi frm, 1                # RTZ
        fcvt.w.s t1, f2
        csrwi frm, 3                # RUP
        fcvt.w.s t2, f2
        csrwi frm, 4                # RMM
        fcvt.w.s t3, f2
        csrwi frm, 0                # RNE
        fcvt.w.s t4, f2
        csrwi frm, 3
        fcvt.w.s t5, f2, rtz        # static mode ignores frm
        CHECK t1, 2
        CHECK t2, 3
        CHECK t3, 3
        CHECK t4, 2
        CHECK t5, 2

# ---- 9: load -> CSR write, CSR read -> store and address
        li    x30, 9
        li    t0, 0x64
        sw    t0, 0(a0)
        lw    t1, 0(a0)
        csrw  fcsr, t1
        csrr  t2, fcsr
        sw    t2, 4(a0)
        lw    t3, 4(a0)
        CHECK t3, 0x64
        li    t0, 0x1c
        csrw  fflags, t0
        csrr  t1, fflags
        sw    t0, 0x400(t1)
        lw    t2, 0x41c(x0)
        CHECK t2, 0x1c

# ---- 10: wrong-path CSR writes and FP flags have no effect
        li    x30, 10
        csrwi fcsr, 0
        j     wp
        .balign 32
wp:
        beq   x0, x0, wp1
        csrwi fcsr, 31
        fdiv.s f4, f1, f0
        csrwi frm, 3
wp1:
        csrr  t1, fcsr
        CHECK t1, 0
        j     wp2
        .balign 32
wp2:
        beq   x0, x0, wp3
        fdiv.s f4, f1, f0
        csrwi fflags, 31
wp3:
        csrr  t1, fcsr
        CHECK t1, 0

# ---- 11: CSR and FP instructions held in EX by a D-cache miss run once
        li    x30, 11
        li    t0, 0x15
        j     sw1
        .balign 32
sw1:
        csrwi fcsr, 2
        lw    t2, 64(a0)            # miss
        csrrw t1, fcsr, t0          # a second execution would return 0x15
        csrr  t3, fcsr
        CHECK t1, 2
        CHECK t3, 0x15
        j     sw2
        .balign 32
sw2:
        csrwi fcsr, 0
        lw    t2, 64(a1)            # miss
        fdiv.s f4, f1, f0
        csrr  t3, fcsr
        CHECK t3, 8

# ---- 12: CSR value straight into a branch, loop
        li    x30, 12
        li    s0, 5
        csrwi fflags, 0
cloop:
        csrrsi t1, fflags, 1
        beqz  t1, first
        addi  s1, s1, 1
first:
        addi  s0, s0, -1
        bnez  s0, cloop
        CHECK s1, 4

# ---- 13: other CSRs are a NOP, rd is not written
        li    x30, 13
        li    t1, 123
        csrr  t1, cycle
        CHECK t1, 123

# ---- 14: quiet compare, signalling compare, FP load/store raise nothing
        li    x30, 14
        csrwi fcsr, 0
        li    t0, 0x7fc00000
        sw    t0, 8(a0)
        flw   f8, 8(a0)
        fsw   f8, 12(a0)
        feq.s t1, f8, f1
        fsflags t2, x0
        flt.s t1, f8, f1
        fsflags t3, x0
        CHECK t2, 0
        CHECK t3, 0x10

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
