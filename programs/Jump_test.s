# ============================================================================
# Jump_test.s - JAL, JALR, LUI and AUIPC, and the check of their predicted target
# - link address = PC + 4, also forwarded to the next instructions
# - JALR base forwarded from EX/MEM, MEM/WB and a load, odd targets, negative offsets
# - one JALR with changing targets: predicted taken with the right and the wrong target
# - a conditional branch that shares its BTB entry with a jump
# PASS: x31 = 0x600D, FAIL: x31 = 0xBAD0 and x30 = number of the check
# build: programs/build_program.sh Jump_test.s
# ============================================================================
        .option norelax
        .option norvc
        .text
        .globl _start

# address of a label (program starts at 0), needs no linker: addi x<rd>, x0, sym
.macro ADDR rd, sym
        .word (\sym - _start) * 0x100000 + \rd * 0x80 + 0x13
.endm

.macro EXPECT reg, sym
        addi  x30, x30, 1
        ADDR  29, \sym
        bne   \reg, x29, fail
.endm

_start: li    x30, 0
        li    x28, 0
        # link address and its forwarding
        jal   x1, 1f
l1:     j     fail
1:      EXPECT x1, l1
        jal   x1, 1f
l2:     j     fail
1:      addi  x2, x1, 0             # link from EX/MEM
        addi  x3, x1, 4             # and from MEM/WB
        addi  x3, x3, -4
        EXPECT x2, l2
        EXPECT x3, l2
        ADDR  5, 1f
        jalr  x1, 0(x5)
l3:     j     fail
1:      EXPECT x1, l3
        # link and base are the same register
        ADDR  5, 1f
        jalr  x5, 0(x5)
l4:     j     fail
1:      EXPECT x5, l4
        # bit 0 of the target is cleared
        ADDR  5, 1f
        addi  x5, x5, 1
        jalr  x1, 0(x5)
l5:     j     fail
1:      EXPECT x1, l5
        ADDR  5, 1f
        jalr  x1, 1(x5)
l6:     j     fail
1:      EXPECT x1, l6
        auipc x4, 0                 # the PC itself is right as well
l7:     addi  x4, x4, 4
        EXPECT x4, l7
        # base from a load, negative offset
        ADDR  5, 1f
        addi  x5, x5, 2000
        sw    x5, 1024(x0)
        lw    x6, 1024(x0)
        jalr  x1, -2000(x6)
l8:     j     fail
1:      EXPECT x1, l8
        # LUI and AUIPC, forwarded at once. rs1 and rs2 fields of LUI are not operands
        lui   x7, 0x12345
        addi  x8, x7, 0x678
        li    x9, 0x12345678
        bne   x8, x9, fail
        li    x5, -1
        lui   x7, 0x28              # rs1 field = x5
        srli  x8, x7, 12
        addi  x8, x8, -0x28
        bnez  x8, fail
        lui   x7, 0xFFFFF
        addi  x8, x7, -1
        li    x9, 0xFFFFEFFF
        bne   x8, x9, fail

        # one JALR with four targets, each adds its own value.
        # the targets differ in one bit only, the lowest and higher ones
        li    x10, 0                # sum
        li    x11, 64               # rounds
        li    x12, 0x1E4B1B8D       # 2 bits of target per round
        ADDR  13, tgt
loop:   andi  x14, x12, 3
        srli  x15, x12, 2           # rotate by 2
        slli  x12, x12, 30
        or    x12, x12, x15
        li    x16, 4                # 4, 8, 16, 32
        sll   x16, x16, x14
        add   x17, x13, x16
        jalr  x1, 0(x17)
back:   addi  x11, x11, -1
        bnez  x11, loop
        EXPECT x1, back
        # 64 rounds = 4 turns of the 16 codes in x12: each code occurs 4 times per turn
        li    x9, 16*(1 + 2 + 4 + 8)
        addi  x30, x30, 1
        bne   x10, x9, fail

        # a jump and a branch 128 bytes apart share a BTB entry
        li    x11, 20
        li    x10, 0
2:      jal   x1, share
        addi  x11, x11, -1
        bnez  x11, 2b
        li    x9, 20
        addi  x30, x30, 1
        bne   x10, x9, fail
        # calls from two places, the return is predicted with the other one
        li    x11, 10
        li    x10, 0
3:      jal   x1, func
r1:     EXPECT x1, r1
        jal   x1, func
r2:     EXPECT x1, r2
        addi  x11, x11, -1
        bnez  x11, 3b
        li    x9, 60
        addi  x30, x30, 1
        bne   x10, x9, fail

        # a branch predicted taken waits in ID for a load, the bubble must not redirect
        li    x8, 0x400
        li    x11, 20
        li    x10, 0
5:      addi  x10, x10, 1
        addi  x11, x11, -1
        sw    x11, 0(x8)
        lw    x12, 0(x8)
        bnez  x12, 5b
        li    x9, 20
        addi  x30, x30, 1
        bne   x10, x9, fail

        li    x31, 0x600D
        .word 0xFFFFFFFF
fail:   li    x31, 0xBAD0
        .word 0xFFFFFFFF

func:   addi  x10, x10, 3
        jalr  x0, 0(x1)
        .balign 128
share:  j     4f
        j     fail
4:      nop
        .balign 128
        beq   x0, x1, fail          # never taken, same BTB entry as the jump
        addi  x10, x10, 1
        ret
        .balign 128
tgt:    j     fail
        j     a0_                   # +4
        j     a1_                   # +8
        j     fail
        j     a2_                   # +16
        j     fail
        j     fail
        j     fail
        j     a3_                   # +32
        j     fail
a0_:    addi  x10, x10, 1
        ret
a1_:    addi  x10, x10, 2
        ret
a2_:    addi  x10, x10, 4
        ret
a3_:    addi  x10, x10, 8
        ret
