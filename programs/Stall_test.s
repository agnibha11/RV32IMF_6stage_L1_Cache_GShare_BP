# ============================================================
# Stall_test.s  --  stalls, squashes and forwarding (integer only)
# Project : RV32IMF 6-Stage Pipelined Processor
# Author  : Agnibha Sarkar
# First Updated: 20-12-2026
#
# Self-checking: x31 = 0x600D on pass, else the failing check number.
# 1-8 : WB forwarding and I-cache fetch during a D-cache miss, one check
#       per alignment in the cache line. Each runs 4 times (I-cache cold/warm).
# 9   : misprediction while a wrong-path load-use bubble is active
# 10  : misprediction while a wrong-path HALT is in ID
# 11  : the instruction at address 0 runs only once
# ============================================================

.macro MISS n
        li    x30, \n
        li    s0, 4
        mv    a0, s1
        j     1f
        .balign 32
1:
        .rept \n - 1
        nop
        .endr
        li    t0, 5
        li    t4, 0
        nop
        nop
        addi  t0, x0, 77            # in WB when the load misses
        lw    t1, 0(a0)
        addi  t2, t0, 1             # 78
        addi  t4, t4, 1             # every bit of t4 = one instruction
        addi  t4, t4, 2
        addi  t4, t4, 4
        addi  t4, t4, 8
        addi  t4, t4, 16
        addi  t4, t4, 32
        addi  t4, t4, 64
        li    t3, 78
        bne   t2, t3, fail
        li    t3, 127
        bne   t4, t3, fail
        addi  a0, a0, 0x400         # same D-cache index, other tag -> miss
        addi  s0, s0, -1
        bnez  s0, 1b
        addi  s1, s1, 32            # next D-cache line
.endm

.section .text
.globl _start

_start:
        addi  s2, s2, 1             # must run only once
        li    s1, 0x400

        MISS  1
        MISS  2
        MISS  3
        MISS  4
        MISS  5
        MISS  6
        MISS  7
        MISS  8

        li    x30, 9
        li    t1, 0
        j     bub
        .balign 32
bub:
        beq   x0, x0, bub_ok        # not in the BTB yet -> mispredicted
        lw    t1, 0(s1)
        addi  t1, t1, 1
        j     fail
        j     fail
        j     fail
bub_ok:
        bne   t1, x0, fail

        li    x30, 10
        j     hlt
        .balign 32
hlt:
        j     hlt_ok
        nop
        .word 0xFFFFFFFF
        j     fail
        j     fail
        j     fail
hlt_ok:
        li    x30, 11
        li    t0, 8
again:
        addi  t0, t0, -1
        beqz  t0, once
        j     again                 # predicted taken after the first time
once:
        li    t0, 1
        bne   s2, t0, fail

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
