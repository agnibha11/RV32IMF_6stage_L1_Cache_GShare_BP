#====================================================
# Project     : RV32IMF 6-Stage Pipelined Processor
# Author      : Agnibha Sarkar
# First Updated: 20-12-2026
#
# Prints a random RV32IMF + Zicsr program for the given seed.
# Loops, branches, calls, conflicting cache lines, all rounding modes
# (static and from frm), the exception flags and bursts of multi-cycle
# operations. Assembled twice: for the
# core, and with QEMU=1 for qemu-riscv32, which dumps its registers.
#
# usage: python3 gen.py SEED > prog.s   (normally called by run.sh)
#====================================================
import random,sys
seed=int(sys.argv[1]); R=random.Random(seed); ri=R.randrange; ch=R.choice
X=[3,5,6,7,10,11,12,13,14,15]; F=list(range(0,8)); BASE=["x8","x9","x18"]
OFF=[0,4,28,32,36,64,992,996]  # few lines, three bases 1 KB apart -> conflicts and dirty evictions
x=lambda:f"x{ch(X)}"; xs=lambda:f"x{ch(X+[0])}"; f=lambda:f"f{ch(F)}"
RM='rne rtz rdn rup rmm dyn dyn dyn'.split()
lab=0
def op():
    k=ri(100)
    if k<14: return [f"{ch('add sub xor or and sll srl sra slt sltu'.split())} {x()},{xs()},{xs()}"]
    if k<22: return [f"{ch('addi xori ori andi slti sltiu'.split())} {x()},{xs()},{ri(-2048,2048)}"]
    if k<26: return [f"{ch('mul mulh mulhsu mulhu div divu rem remu'.split())} {x()},{xs()},{xs()}"]
    if k<36: return [f"{ch(['lw']*4+['lh','lhu','lb','lbu'])} {x()},{ch(OFF)}({ch(BASE)})"]
    if k<42: return [f"{ch(['sw']*4+['sh','sb'])} {xs()},{ch(OFF)}({ch(BASE)})"]
    if k<48: return [f"flw {f()},{ch(OFF)}({ch(BASE)})"]
    if k<53: return [f"fsw {f()},{ch(OFF)}({ch(BASE)})"]
    if k<59: return [f"{ch('fmadd.s fmsub.s fnmsub.s fnmadd.s'.split())} {f()},{f()},{f()},{f()},{ch(RM)}"]
    if k<67: return [f"{ch('fadd.s fsub.s fmul.s fdiv.s'.split())} {f()},{f()},{f()},{ch(RM)}"]
    if k<69: return [f"fsqrt.s {f()},{f()},{ch(RM)}"]
    if k<73: return [f"{ch('fsgnj.s fsgnjn.s fsgnjx.s fmin.s fmax.s'.split())} {f()},{f()},{f()}"]
    if k<76: return [f"{ch('feq.s flt.s fle.s'.split())} {x()},{f()},{f()}"]
    if k<80: return [f"{ch(['fcvt.w.s','fcvt.wu.s'])} {x()},{f()},{ch(RM)}"]
    if k<84: return [f"{ch(['fcvt.s.w','fcvt.s.wu'])} {f()},{xs()},{ch(RM)}"]
    if k<86: return [ch([f"fmv.x.w {x()},{f()}",f"fmv.w.x {f()},{xs()}",f"fclass.s {x()},{f()}"])]
    d=ch([x(),x(),"x0"])
    c=ri(9); t=x()
    return [[f"csrrw {d},fflags,{xs()}"],[f"csrrs {d},{ch(['fflags','frm','fcsr'])},x0"],[f"csrrs {d},{ch(['fflags','fflags'])},{xs()}"],
            [f"csrrc {d},{ch(['fflags','frm','fcsr'])},{xs()}"],[f"csrrwi {d},frm,{ri(5)}"],[f"csrrwi {d},{ch(['fflags','fcsr'])},{ri(32)}"],
            [f"csrrsi {d},{ch(['fflags','fcsr'])},{ri(32)}"],[f"csrrci {d},{ch(['fflags','frm','fcsr'])},{ri(32)}"],
            [f"andi {t},{xs()},{ch([0x7f,0x1f,0x3f])}",f"csrrw {d},{'fcsr'},{t}"]][c]
def burst():    # back-to-back multi-cycle operations, few dependencies, so that the units fill up
    L=[]
    for _ in range(ri(3,10)):
        k=ri(16)
        if k<8: L.append(f"{ch('fmadd.s fmsub.s fnmsub.s fnmadd.s'.split())} {f()},{f()},{f()},{f()},{ch(RM)}" if k<3 else f"{ch('fadd.s fsub.s fmul.s'.split())} {f()},{f()},{f()},{ch(RM)}")
        elif k<11: L.append(f"{ch('mul mulh mulhsu mulhu'.split())} {x()},{xs()},{xs()}")
        elif k<12: L.append(f"{ch('div divu rem remu'.split())} {x()},{xs()},{xs()}")
        elif k<13: L.append(ch([f"fdiv.s {f()},{f()},{f()},{ch(RM)}",f"fsqrt.s {f()},{f()},{ch(RM)}"]))
        else: L+=op()
    return L
def block(n):
    global lab; L=[]
    while n>0:
        k=ri(100)
        if k<9:
            lab+=1; b=f"L{lab}"; m=ri(1,5)
            L.append(f"{ch('beq bne blt bge bltu bgeu'.split())} {xs()},{xs()},{b}")
            for _ in range(m): L+=op()
            L.append(b+":"); n-=m+1
        elif k<11: L.append(f"jal x1,fn{ri(2)}"); n-=1
        elif k<12:
            lab+=1; L.append(f"jal x0,L{lab}"); L+=op(); L.append(f"L{lab}:"); n-=2
        elif k<17: o=burst(); L+=o; n-=len(o)
        else: o=op(); L+=o; n-=len(o)
    return L
fl=[0x3f800000,0x7f7fffff,0x00800001,0x7f800000,0x7fa00000,0xbfc00000,0x00000003,0x4b800001,0x3f000000,0xcf000000]
P=[".globl _start","_start:"," j main"]
for i in range(2): P+=[f"fn{i}:"]+sum([op() for _ in range(ri(1,6))],[])+[" ret"]
P+=["main:",".ifdef QEMU"," la x8,buf",".else"," li x8,0x400"," nop",".endif"," addi x9,x8,0x400"," addi x18,x9,0x400"]
P+=[f" li x5,{hex(R.getrandbits(32))}"]
for b in BASE:
    for o in OFF: P+=[f" li x6,{hex(ch(fl+[R.getrandbits(32)]*4))}",f" sw x6,{o}({b})"]
for r in X: P.append(f" li x{r},{hex(ch([ri(64),R.getrandbits(32),0x80000000,0xffffffff]))}")
for r in F: P+=[f" li x4,{hex(ch(fl+[(ri(2)<<31)|(ri(100,160)<<23)|ri(1<<23)]*6))}",f" fmv.w.x f{r},x4"]
P+=[" fsflags x0"," fsrm x0"," li x20,%d"%ri(2,5)]+[" nop"]*ri(8)+["loop:"]
P+=block(ri(60,200))
P+=[" addi x20,x20,-1"," beqz x20,end"," j loop","end:"," csrrs x21,fcsr,x0"," li x22,0"]
for b in BASE:
    for o in OFF: P+=[f" lw x23,{o}({b})"," slli x24,x22,5"," srli x22,x22,27"," or x22,x22,x24"," xor x22,x22,x23"]
P+=[".ifdef QEMU"," la x8,dump"]+[f" sw x{i},{i*4}(x8)" for i in range(32)]+[f" fsw f{i},{128+i*4}(x8)" for i in range(32)]
P+=[" li a0,1"," mv a1,x8"," li a2,256"," li a7,64"," ecall"," li a0,0"," li a7,93"," ecall",".else"," .word 0xffffffff"," .word 0x13"," .word 0x13"," .word 0x13"," .endif"]
P+=[" nop"]*8+[".ifdef QEMU",".bss",".balign 4096","buf: .space 4096","dump: .space 256",".endif"]
print("\n".join(P))
