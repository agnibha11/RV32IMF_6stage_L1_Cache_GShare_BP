# ============================================================
# MultiCycle_test.s  --  MUL, DIV and FP operations that take several cycles
# Project : RV32IMF 6-Stage Pipelined Processor
# Author  : Agnibha Sarkar
# First Updated: 21-12-2026
# Last Updated : 23-12-2026  (checks 28 and 29)
#
# Self-checking: x31 = 0x600D on pass, else the failing check number.
# Everything runs twice (I-cache and branch predictor cold / warm).
# 1-3   : dependent and independent operations, MUL between FP operations
# 4-8   : younger short operation writes the same register (WAW)
# 9-12  : divider: back to back, chained, busy write port, x0
# 13-14 : wrong-path and older operations around a mispredicted branch
# 15-17 : stores of pending results, D-cache misses while they finish
# 18-22 : exception flags and frm
# 23    : every unit directly behind a mispredicted branch
# 24-25 : results that arrive while a store misses, one check per distance
# 26    : both units finish together
# 27    : D-cache index, offsets that leave the cache line
# 28    : a quotient is ready while muladd holds two FP results and the next FP operation starts
# 29    : a quotient is ready in the cycle in which an FP operation starts
# The last division is still running when HALT is fetched.
# ============================================================

.macro EXPECT reg, val
        li    t6, \val
        bne   \reg, t6, fail
.endm
.macro EXPECTF freg, val
        fmv.x.w t5, \freg
        EXPECT t5, \val
.endm

# the instruction is in EX when the branch redirects (not in the BTB in the first round)
.macro WRONG insn:vararg
        .balign 8
        beq   x0, x0, 9f
        \insn
        nop
        .balign 32
9:
.endm
# the result waits in M5 while a store with a D-cache miss is in MEM
.macro STMISS op, n
        sw    t1, 0(a6)
        fmv.w.x f10, x0
        nop
        \op  f10, f2, f3, f1
        .rept \n
        beq   x0, x1, fail          # writes no register
        .endr
        sw    t1, 0(a7)
        nop
        fmadd.s f11, f10, f1, f1
        EXPECTF f11, 0x41000000
.endm
.macro COLLIDE n
        li    a0, 0
        li    t3, 200
        fmv.w.x f10, x0
        .rept 6
        nop
        .endr
        divu  a0, t3, t0            # 8 bits, 8 steps
        .rept \n
        beq   x0, x1, fail
        .endr
        fadd.s f10, f1, f1
        .rept 12
        beq   x0, x1, fail
        .endr
        EXPECT a0, 100
        EXPECTF f10, 0x40000000
.endm
.macro DIVROOM n
        li    s3, 2                 # second round without I-cache misses
7:      fdiv.s f10, f1, f1          # 1.0
        .rept 9
        beq   x0, x1, fail
        .endr
        fadd.s f11, f1, f1
        fadd.s f12, f1, f1
        .rept \n                    # these keep both results in muladd
        addi  s2, x0, 0
        .endr
        fmul.s f13, f1, f1
        .rept 4
        addi  s2, x0, 0
        .endr
        EXPECTF f10, 0x3F800000
        EXPECTF f12, 0x40000000
        EXPECTF f13, 0x3F800000
        fmv.w.x f10, x0
        fmv.w.x f13, x0
        addi  s3, s3, -1
        bnez  s3, 7b
.endm
.macro DIVSAME n
        li    s3, 2
7:      fdiv.s f10, f1, f1
        .rept \n
        beq   x0, x1, fail
        .endr
        fadd.s f12, f1, f1
        EXPECTF f10, 0x3F800000
        EXPECTF f12, 0x40000000
        fmv.w.x f10, x0
        fmv.w.x f12, x0
        addi  s3, s3, -1
        bnez  s3, 7b
.endm
.macro DIVMISS n
        sw    t1, 0(a6)
        li    a0, 0
        li    t3, 1
        div   a0, t3, t3            # 1 step
        .rept \n
        beq   x0, x1, fail
        .endr
        sw    t1, 0(a7)
        nop
        addi  a1, a0, 1
        EXPECT a1, 2
.endm

.section .text
.globl _start

_start:
        li    s11, 2
        li    x1, 1
        li    s1, 0x400
        li    t0, 0x3f800000        # 1.0
        fmv.w.x f1, t0
        li    t0, 0x40000000        # 2.0
        fmv.w.x f2, t0
        li    t0, 0x40400000        # 3.0
        fmv.w.x f3, t0
        fmv.w.x f0, x0
again:
        li    x30, 1                # every operation uses the one before
        fadd.s f10, f1, f2          # 3
        fmul.s f10, f10, f3         # 9
        fmadd.s f10, f10, f2, f1    # 19
        fnmsub.s f10, f10, f1, f10  # 0
        fsub.s f10, f10, f3         # -3
        fdiv.s f10, f10, f2         # -1.5
        fcvt.w.s t0, f10, rtz       # -1
        mul   t0, t0, t0            # 1
        fcvt.s.w f10, t0
        fsqrt.s f10, f10
        fadd.s f10, f10, f2         # 3
        fdiv.s f11, f3, f10         # divisor not ready
        EXPECTF f11, 0x3f800000
        fsub.s f10, f10, f2
        EXPECTF f10, 0x3f800000

        li    x30, 2                # independent, the pipeline fills up
        fmadd.s f10, f1, f1, f1     # 2
        fmadd.s f11, f2, f1, f1     # 3
        fmadd.s f12, f3, f1, f1     # 4
        fmadd.s f13, f2, f2, f1     # 5
        fmadd.s f14, f2, f3, f0     # 6
        fmadd.s f15, f2, f3, f1     # 7
        fmadd.s f16, f3, f2, f2     # 8
        fadd.s f10, f10, f11
        fadd.s f12, f12, f13
        fadd.s f14, f14, f15
        fadd.s f10, f10, f12
        fadd.s f14, f14, f16
        fadd.s f10, f10, f14
        fcvt.w.s t0, f10
        EXPECT t0, 35

        li    x30, 3                # the multiplier is shared, the write port is busy
        li    t1, 7
        li    t2, -3
        fmul.s f10, f2, f3
        mul   a0, t1, t2
        fmul.s f11, f3, f3
        mulh  a1, t1, t2
        fmul.s f12, f2, f2
        mulhu a2, t1, t2
        mulhsu a3, t2, t1
        fmul.s f13, f3, f1
        mul   a4, a0, a0            # 441
        mul   a5, a4, t1            # 3087
        EXPECT a0, -21
        EXPECT a1, -1
        EXPECT a2, 6
        EXPECT a3, -1
        EXPECT a5, 3087
        EXPECTF f10, 0x40c00000
        EXPECTF f11, 0x41100000
        EXPECTF f12, 0x40800000
        EXPECTF f13, 0x40400000

        li    x30, 4                # fmadd, then a move to the same register
        fmadd.s f10, f3, f3, f3
        fsgnj.s f10, f1, f1
        fmv.x.w t0, f10
        nop
        nop
        nop
        nop
        EXPECT t0, 0x3f800000
        EXPECTF f10, 0x3f800000

        li    x30, 5                # fdiv, then fadd and flw
        sw    t0, 0(s1)
        fdiv.s f10, f3, f2
        fadd.s f10, f1, f1
        fdiv.s f11, f3, f2
        flw   f11, 0(s1)
        .rept 20
        nop
        .endr
        EXPECTF f10, 0x40000000
        EXPECTF f11, 0x3f800000

        li    x30, 6                # div, then addi, mul and lw
        li    t1, 1000
        li    t2, 7
        div   a0, t1, t2
        addi  a0, x0, 5
        divu  a1, t1, t2
        mul   a1, t2, t2
        rem   a2, t1, t2
        lw    a2, 0(s1)
        .rept 20
        nop
        .endr
        EXPECT a0, 5
        EXPECT a1, 49
        EXPECT a2, 0x3f800000

        li    x30, 7                # the other way round
        addi  a0, x0, 5
        div   a0, t1, t2
        mul   a1, t2, t2
        rem   a1, t1, t2
        fmv.w.x f10, x0
        fmul.s f10, f2, f3
        fcvt.s.w f11, t2
        fadd.s f11, f11, f1
        EXPECT a0, 142
        EXPECT a1, 6
        EXPECTF f10, 0x40c00000
        EXPECTF f11, 0x41000000

        li    x30, 8                # x5 and f5 are different registers
        li    t0, 11
        fmul.s f5, f2, f3
        addi  t0, t0, 1
        fadd.s f5, f5, f1
        EXPECT t0, 12
        EXPECTF f5, 0x40e00000

        li    x30, 9                # the divider takes one operation at a time
        li    t0, 0x80000000
        li    t1, -1
        div   a0, t0, t1
        rem   a1, t0, t1
        divu  a2, t0, t1
        remu  a3, t0, t1
        fdiv.s f10, f3, f2
        div   a4, t0, x0
        fsqrt.s f11, f2
        rem   a5, t0, x0
        EXPECT a0, 0x80000000
        EXPECT a1, 0
        EXPECT a2, 0
        EXPECT a3, 0x80000000
        EXPECT a4, -1
        EXPECT a5, 0x80000000
        EXPECTF f10, 0x3fc00000
        EXPECTF f11, 0x3fb504f3

        li    x30, 10               # chained
        li    a0, 100000000
        li    t1, 10
        .rept 7
        divu  a0, a0, t1
        .endr
        EXPECT a0, 10

        li    x30, 11               # every instruction after the div writes a register
        li    a0, 0
        li    a1, 0
        li    t1, 1000
        div   a2, t1, t2
        .rept 40
        addi  a0, a0, 1
        .endr
        add   a1, a2, a0
        EXPECT a1, 182

        li    x30, 12               # x0 stays 0
        div   x0, t1, t2
        mul   x0, t1, t2
        add   a0, x0, x0
        .rept 20
        add   a0, a0, x0
        .endr
        EXPECT a0, 0

        li    x30, 13               # wrong path: nothing may be written, no flags
        fsflags x0
        li    a0, 1
        li    a1, 2
        li    a2, 3
        fmv.s f10, f1
        fmv.s f11, f1
        j     wp
        .balign 32
wp:
        beq   x0, x0, wp_ok         # not in the BTB in the first round -> mispredicted
        div   a0, t1, t2
        fdiv.s f10, f1, f3
        fdiv.s f10, f1, f0
wp2:
        mul   a1, t1, t2
        fadd.s f11, f3, f3
        fcvt.w.s a2, f1
        .balign 32
wp_ok:
        li    t0, 2                 # taken once, not taken once: one of them is mispredicted
1:      addi  t0, t0, -1
        bnez  t0, 2f
        j     3f
        fcvt.w.s a2, f3
        fdiv.s f10, f1, f3
2:      j     1b
        mul   a1, t1, t1
        fmul.s f11, f3, f3
3:
        .rept 24
        nop
        .endr
        frflags t0
        EXPECT t0, 0
        EXPECT a0, 1
        EXPECT a1, 2
        EXPECT a2, 3
        EXPECTF f10, 0x3f800000
        EXPECTF f11, 0x3f800000

        li    x30, 14               # older operations finish although the branch is mispredicted
        li    t0, 4
4:      addi  t0, t0, -1
        andi  t3, t0, 1
        div   a0, t1, t2
        fmadd.s f10, f2, f3, f1
        mul   a1, t2, t0
        beqz  t3, 5f
        fadd.s f10, f1, f1
        addi  a0, x0, 1
5:      fmadd.s f11, f3, f3, f10
        bnez  t0, 4b
        EXPECT a0, 142
        EXPECT a1, 0
        EXPECTF f11, 0x41800000

        li    x30, 15               # store of a result that is still being computed
        fmul.s f10, f2, f3
        fsw   f10, 4(s1)
        fdiv.s f11, f3, f2
        fsw   f11, 8(s1)
        mul   a0, t2, t2
        sw    a0, 12(s1)
        div   a1, t1, t2
        sw    a1, 16(s1)
        lw    a0, 4(s1)
        lw    a1, 8(s1)
        lw    a2, 12(s1)
        lw    a3, 16(s1)
        EXPECT a0, 0x40c00000
        EXPECT a1, 0x3fc00000
        EXPECT a2, 49
        EXPECT a3, 142

        li    x30, 16               # D-cache misses while the results arrive, one check per distance
        addi  a6, s1, 0x400         # same index, other tag: every access misses
        addi  a7, a6, 0x400
        sw    t1, 0(a7)
        fmadd.s f10, f2, f3, f1
        lw    a0, 0(s1)
        fmadd.s f11, f2, f3, f2
        nop
        lw    a1, 0(a7)
        fmadd.s f12, f2, f3, f3
        mul   a3, t1, t2
        sw    a3, 0(a6)
        fdiv.s f13, f3, f2
        fmadd.s f14, f2, f3, f0
        fmadd.s f15, f3, f3, f0
        fmadd.s f16, f3, f3, f1
        lw    a2, 0(a7)
        lw    a4, 0(a6)
        fadd.s f17, f13, f16
        EXPECT a0, 0x3f800000
        EXPECT a1, 1000
        EXPECT a2, 1000
        EXPECT a4, 7000
        EXPECTF f10, 0x40e00000
        EXPECTF f11, 0x41000000
        EXPECTF f12, 0x41100000
        EXPECTF f14, 0x40c00000
        EXPECTF f15, 0x41100000
        EXPECTF f17, 0x41380000

        li    x30, 17               # the divider finishes during a miss
        div   a0, t2, t2
        lw    a1, 0(s1)
        add   a2, a0, a1
        div   a0, t2, t2
        nop
        nop
        lw    a1, 0(a7)
        add   a2, a2, a0
        add   a2, a2, a1
        EXPECT a2, 0x3f8003ea

        li    x30, 18               # flags are complete when they are read
        fsflags x0
        fdiv.s f10, f1, f3
        frflags a0
        fsflags x0
        fdiv.s f10, f1, f0
        frflags a1
        fsflags x0
        fmul.s f10, f5, f0
        fcvt.wu.s a3, f10
        fsqrt.s f11, f2
        frflags a2
        EXPECT a0, 1
        EXPECT a1, 8
        EXPECT a2, 1

        li    x30, 19               # conversions raise their flags one cycle after EX
        fsflags x0
        fdiv.s f10, f3, f2          # exact
        fcvt.w.s a0, f10
        frflags a1
        fneg.s f11, f1
        fsflags x0
        fcvt.wu.s a2, f11
        csrrci a3, fflags, 16
        frflags a4
        EXPECT a0, 2
        EXPECT a1, 1
        EXPECT a3, 16
        EXPECT a4, 0

        li    x30, 20               # flags of an older operation do not appear after a clear
        fdiv.s f10, f1, f3
        fmul.s f11, f10, f10
        fsflags x0
        .rept 20
        nop
        .endr
        frflags a0
        EXPECT a0, 0

        li    x30, 21               # operations keep the rounding mode they started with
        fsrmi 3                     # RUP
        fdiv.s f10, f1, f3
        fsrmi 1                     # RTZ
        fdiv.s f11, f1, f3
        fsrmi 3
        fadd.s f12, f1, f10
        fsrmi 1
        fadd.s f13, f1, f10
        fsrmi 0
        EXPECTF f10, 0x3eaaaaab
        EXPECTF f11, 0x3eaaaaaa
        EXPECTF f12, 0x3faaaaab
        EXPECTF f13, 0x3faaaaaa

        li    x30, 22               # an integer division has no flags
        fsflags x0
        div   a0, t1, x0
        frflags a1
        EXPECT a0, -1
        EXPECT a1, 0

        li    x30, 23
        fsflags x0
        li    a0, 1
        fmv.s f10, f1
        WRONG fdiv.s f10, f1, f3
        WRONG fadd.s f10, f1, f12
        WRONG fmadd.s f10, f3, f3, f12
        WRONG div a0, t1, t2
        WRONG mul a0, t1, t2
        WRONG fcvt.w.s a0, f12
        WRONG fsqrt.s f10, f2
        .rept 20
        nop
        .endr
        frflags t0
        EXPECT t0, 0
        EXPECT a0, 1
        EXPECTF f10, 0x3f800000

        fsflags x0                  # flags of the pipelined operations
        fadd.s f10, f1, f12
        frflags a0
        EXPECT a0, 1

        li    x30, 24
        STMISS fmadd.s, 0
        STMISS fmadd.s, 1
        STMISS fmadd.s, 2
        STMISS fmadd.s, 3
        STMISS fmadd.s, 4
        li    x30, 25
        DIVMISS 0
        DIVMISS 1
        DIVMISS 2
        DIVMISS 3
        DIVMISS 4
        DIVMISS 5
        DIVMISS 6

        li    x30, 26               # both units finish in the same cycle in one of them
        li    t0, 2
        COLLIDE 0
        COLLIDE 1
        COLLIDE 2
        COLLIDE 3
        COLLIDE 4
        COLLIDE 5
        COLLIDE 6
        COLLIDE 7
        COLLIDE 8
        COLLIDE 9
        li    a0, 0                 # both results held by writing instructions, then one slot
        fmv.w.x f10, x0
        divu  a0, t3, t0
        fadd.s f10, f1, f1
        .rept 30
        addi  s2, x0, 0
        .endr
        .rept 12
        beq   x0, x1, fail
        .endr
        EXPECT a0, 100
        EXPECTF f10, 0x40000000

        li    x30, 27
        li    t0, 111
        li    t3, 222
        addi  a0, s1, 28
        sw    t0, 4(a0)             # line 1
        sw    t3, 100(a0)           # line 4
        sw    x0, 0(a0)             # line 0
        addi  a1, s1, 256
        lw    a2, -224(a1)
        lw    a3, -128(a1)
        EXPECT a2, 111
        EXPECT a3, 222

        li    x30, 28
        DIVROOM 5
        DIVROOM 6
        DIVROOM 7
        DIVROOM 8
        DIVROOM 9

        li    x30, 29
        DIVSAME 16
        DIVSAME 17
        DIVSAME 18
        DIVSAME 19
        DIVSAME 20

        addi  s11, s11, -1
        beqz  s11, pass
        j     again

pass:
        li    t0, 0x12027           # 3 * 0x600D
        li    t1, 3
        divu  x31, t0, t1
        .word 0xffffffff            # HALT
        nop
        nop
fail:
        mv    x31, x30
        .word 0xffffffff
        nop
        nop
