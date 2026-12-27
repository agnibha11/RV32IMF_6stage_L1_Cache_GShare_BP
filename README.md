# RV32IMF 6-Stage Pipelined Processor with Multi-Cycle Arithmetic Units, Level 1 Instruction/Data Caches and a Gshare + BTB Dynamic Branch Predictor

A synthesizable RTL implementation of a 32-bit RISC-V processor implementing the **RV32I** base integer ISA, the **RV32M** multiply/divide extension and the **RV32F** single-precision floating-point extension, with the **Zicsr** instructions for the floating-point control and status register. The core is a six-stage in-order pipeline with full operand forwarding, a load-use interlock, pipelined multiply and fused multiply-add, an iterative divider and square root that run beside the pipeline, split direct-mapped L1 instruction and data caches (the data cache is write-back / write-allocate), and a Gshare + Branch Target Buffer dynamic branch predictor. The design is written in Verilog-2001 and is verified module-by-module with self-checking testbenches built around reference golden models and scoreboards, and as a whole core against QEMU.

<p align="center">
  <a href="images/architecture.svg"><img src="images/architecture.png" alt="Block diagram of the six-stage pipeline: caches, branch predictor, register files, ALU, CSR file, FPU, hazard and forwarding unit, and the multi-cycle units muladd and divsqrt" width="900"></a>
</p>

The figure shows the whole core; click it for a zoomable version. Black wires are data, blue wires are control. The box at the bottom holds the two multi-cycle units, which take their operands in EX and return their results through MEM/WB (Section 5.4).

---

## Table of Contents

- [1. Pipeline overview](#1-pipeline-overview)
  - [1.1 Per-stage datapath](#11-per-stage-datapath)
  - [1.2 Control encodings](#12-control-encodings)
  - [1.3 What each pipeline register carries](#13-what-each-pipeline-register-carries)
- [2. Supported instruction set (RV32I + RV32M + RV32F + Zicsr)](#2-supported-instruction-set-rv32i--rv32m--rv32f--zicsr)
  - [2.1 Instruction encoding](#21-instruction-encoding)
- [3. Immediate Data Generation](#3-immediate-data-generation)
- [4. Why the fetch stage is split into two, but the memory stage is not](#4-why-the-fetch-stage-is-split-into-two-but-the-memory-stage-is-not)
  - [4.1 The instruction cache forces IF into two stages](#41-the-instruction-cache-forces-if-into-two-stages)
  - [4.2 The memory stage does not need splitting](#42-the-memory-stage-does-not-need-splitting)
  - [4.3 Branch resolution in MEM and its consequence](#43-branch-resolution-in-mem-and-its-consequence)
- [5. Hazards, forwarding, and interlocks](#5-hazards-forwarding-and-interlocks)
  - [5.1 The three forwarded hazards](#51-the-three-forwarded-hazards)
  - [5.2 The load-use interlock (stall + bubble)](#52-the-load-use-interlock-stall--bubble)
  - [5.3 Cache-miss stalls and squashed slots](#53-cache-miss-stalls-and-squashed-slots)
  - [5.4 Multi-cycle operations](#54-multi-cycle-operations)
- [6. Memory hierarchy: direct-mapped L1 caches](#6-memory-hierarchy-direct-mapped-l1-caches)
  - [6.1 Geometry and address decomposition](#61-geometry-and-address-decomposition)
  - [6.2 Instruction cache: controller, states, and data flow](#62-instruction-cache-controller-states-and-data-flow)
  - [6.3 Data cache: controller, states, and data flow (write-back / write-allocate)](#63-data-cache-controller-states-and-data-flow-write-back--write-allocate)
  - [6.4 Backing-memory latency](#64-backing-memory-latency)
- [7. Dynamic branch prediction: Gshare + Branch Target Buffer (BTB)](#7-dynamic-branch-prediction-gshare--branch-target-buffer-btb)
  - [7.1 Gshare: GHR and PHT](#71-gshare-ghr-and-pht)
  - [7.2 Branch Target Buffer: recognition and target](#72-branch-target-buffer-recognition-and-target)
  - [7.3 Prediction data flow (IF2)](#73-prediction-data-flow-if2)
  - [7.4 Resolution and update data flow (MEM)](#74-resolution-and-update-data-flow-mem)
  - [7.5 Committed history and the threaded PHT index](#75-committed-history-and-the-threaded-pht-index)
  - [7.6 Cycle-behavior summary](#76-cycle-behavior-summary)
- [8. Floating-point extension (RV32F)](#8-floating-point-extension-rv32f)
  - [8.1 How floating point fits into the pipeline](#81-how-floating-point-fits-into-the-pipeline)
  - [8.2 Register files and 6-bit register IDs](#82-register-files-and-6-bit-register-ids)
  - [8.3 `FPU`: compares, conversions to integer and moves](#83-fpu-compares-conversions-to-integer-and-moves)
  - [8.4 `muladd`: multiplier and fused multiply-add](#84-muladd-multiplier-and-fused-multiply-add)
  - [8.5 `divsqrt`: divider and square root](#85-divsqrt-divider-and-square-root)
  - [8.6 Rounding modes and special values](#86-rounding-modes-and-special-values)
  - [8.7 Exception flags and the CSR file (Zicsr)](#87-exception-flags-and-the-csr-file-zicsr)
  - [8.8 Cycle-behavior summary](#88-cycle-behavior-summary)
- [9. Performance analysis](#9-performance-analysis)
  - [9.1 Ideal pipeline](#91-ideal-pipeline)
  - [9.2 The CPI model](#92-the-cpi-model)
  - [9.3 Forwarding](#93-forwarding)
  - [9.4 Branch prediction](#94-branch-prediction)
  - [9.5 Caches: average memory access time](#95-caches-average-memory-access-time)
  - [9.6 Combined effect](#96-combined-effect)
- [10. Verification methodology](#10-verification-methodology)
  - [10.1 Module testbenches](#101-module-testbenches)
  - [10.2 Full-system tests](#102-full-system-tests)
  - [10.3 Beyond the testbenches](#103-beyond-the-testbenches)
- [11. Building and running](#11-building-and-running)
- [12. Known simplifications and future work](#12-known-simplifications-and-future-work)

---

## 1. Pipeline overview

The pipeline has **six stages**:

```
IF1  ->  IF2  ->  ID  ->  EX  ->  MEM  ->  WB
```

Instruction fetch is split into two physical stages (**IF1** and **IF2**) to accommodate a *synchronous-read* instruction cache; the reasoning is developed in Section 4. The remaining stages, decode (**ID**), execute (**EX**), memory (**MEM**), and write-back (**WB**), are the classic RISC pipeline stages. Branch resolution and the data-cache access both live in **MEM**.

The stage boundaries are registered by the pipeline latches `if1_if2`, `if_id`, `id_ex`, `ex_mem`, and `mem_wb`. Under ideal conditions the pipeline sustains a throughput of **one instruction retired per cycle (IPC = 1)**; the per-instruction latency from fetch to write-back is **six cycles**. Division, square root and floating-point arithmetic take longer. They leave the pipeline after EX, run in their own units beside MEM and WB, and do not hold up independent instructions (Section 5.4).

### 1.1 Per-stage datapath

**IF1 (`if1_stage`).** Holds the architectural program counter (`ff PC`), a `PC+4` adder, the next-PC selection mux, and the instruction-cache SRAM (`icache_mem`). The next-PC mux is a strict priority network:

```
pc_next = mispredict    ? redirect_pc     // MEM correct-path redirect
        : predict_taken ? predict_target  // IF2 speculative redirect
        :                 pc + 4;         // sequential
```

The SRAM is *indexed* here using `pc_current[9:5]`, but because the cache read is registered, the *data* becomes available only in the next stage. `halt_pc = (en_low | bubble | cache_miss) & ~mispredict` freezes the PC on a decode-side halt, a load-use bubble, or any cache stall. A misprediction overrides all three, because a bubble or HALT in ID is then on the wrong path.

**IF2 (`if2_stage`).** Contains the instruction-cache controller FSM (`icache_ctrl`) and the backing instruction memory (`instrmem`). The controller compares the tag delivered by the SRAM against `pc[12:10]`, produces the fetched instruction word (or a NOP on a miss), asserts `cache_miss` to stall on a miss, and drives the refill machinery. A small pre-decoder extracts the register IDs and the instruction class for the hazard unit, and tells the predictor whether the instruction is a jump or a branch. The predictor is queried with the IF2 program counter (`pc_IF1IF2`), so the prediction is logically made in IF2.

**ID (`id_stage`).** Integer register file (`regfile`), floating-point register file (`fregfile`), immediate generator (`immgen`), and the main decoder (`controlunit`). The integer file has two asynchronous read ports (with a hardwired `x0 = 0`) and one synchronous write port; the floating-point file has a third read port for the fused multiply-add. Because reads are combinational and writes are clocked, a value written by WB in the same cycle it is read in ID is bypassed by the forwarding network (Section 5, hazard 3). The decoder emits every control signal for the downstream stages; on a `bubble` it emits an all-zero (NOP) control word.

**EX (`ex_stage`).** The ALU, the operand muxes, the target adder for branches and jumps, the CSR file (`csrfile`), and the start of the two multi-cycle units `muladd` and `divsqrt`. Each operand mux is a single AND-OR level driven by a one-hot select that was already decided while the instruction was in ID, so EX contains only the forwarding mux and the ALU in series. Every instruction leaves EX with at most one result: `LUI` is computed as `0 + immediate` and the link address of `JAL`/`JALR` as `PC + 4`, both in the ALU. The forwarded `rs2` value produced here is what a store later writes to memory, and the effective address for a load/store (`base + offset`) is computed here, a timing property that matters for the data cache (Section 4.2).

**MEM (`mem_stage`).** The L1 data cache (`dcache_mem` + `dcache_ctrl`) and its backing DRAM (`dmem`), the `FPU` for the simple floating-point operations (Section 8.3), plus **branch resolution and the branch-predictor update**. The actual branch direction (`ALUResult[0]`) is known here, as is the misprediction condition, the correct redirect PC, the PHT/GHR update, and the BTB install. The value to write back is selected at the end of MEM: load data, an integer product, an `FPU` result, or the ALU result.

**WB.** MEM/WB holds a single value with its destination register, so write-back needs no mux. The register drives the write ports of both register files, and bit 5 of the 6-bit destination ID decides which one is written.

### 1.2 Control encodings

Two 2-bit selectors steer the datapath and are produced by `controlunit`:

| `pcSEL` | next-PC source | used by |
|---|---|---|
| `00` | `PC + 4` | sequential |
| `01` | `rs1 + Imm`, LSB cleared | JALR |
| `10` | `PC + Imm` | JAL |
| `11` | branch (taken → `PC + Imm`, else `PC + 4`) | conditional branches |

| `regSEL` | write-back value | produced by |
|---|---|---|
| `00` | data-memory load result | the data cache, in MEM |
| `01` | ALU result, or the result of the FPU or a multi-cycle unit | the unit that executes the instruction |
| `10` | immediate (LUI) | the ALU, as `0 + Imm` |
| `11` | `PC + 4` (JAL/JALR link) | the ALU, as `PC + 4` |

`regSEL` is used only in ID, to choose the ALU operands; it does not travel down the pipeline.

The ALU control field is 5 bits and also encodes the eight M-extension operations, which `muladd` and `divsqrt` decode from the same field. The branch comparators (`equal`, `not_equal`, `SLT`, `SLTU`, `greater_equal`, `greater_equal_sign`) return their boolean result in bit 0 of the ALU output, so **`ALUResult[0]` is the branch-taken signal** consumed in MEM.

### 1.3 What each pipeline register carries

Beyond the usual datapath/control fields, three predictor fields are threaded from fetch so that the prediction can be checked and the branch predictor updated correctly (Section 7):

- `pred_taken`, whether fetch followed the prediction for this instruction.
- `pred_target[31:0]`, the predicted target. It is compared in EX, and only the outcome `target_ok` goes on to MEM.
- `pht_index[11:0]`, the Pattern History Table counter and index used to predict this instruction.

They ride through `if_id → id_ex`, and `pred_taken` and `pht_index` continue through `ex_mem` into `mem_stage`.

For the floating-point extension the register IDs are 6 bits wide, `{isFP, index}` (Section 8.2). `id_ex` also carries the operation `fpOp`, the rounding mode `rm`, the third operand `rs3`, and a 3-bit `exUnit` that names the unit executing the instruction.

---

## 2. Supported instruction set (RV32I + RV32M + RV32F + Zicsr)

All 77 instructions listed below are decoded by `controlunit` and executed by the datapath: the 37 non-system RV32I instructions, the 8 RV32M instructions, the 26 RV32F instructions and the 6 Zicsr instructions. The only CSRs are `fflags`, `frm` and `fcsr`; there is no privileged state. `ecall`, `ebreak`, `fence` and accesses to any other CSR execute as NOPs. A non-standard all-ones word (`0xFFFFFFFF`) is decoded as a custom **HALT** that freezes the PC, used to terminate test programs.

**Integer register-immediate (9)**
`ADDI`, `SLTI`, `SLTIU`, `XORI`, `ORI`, `ANDI`, `SLLI`, `SRLI`, `SRAI`

**Integer register-register (10)**
`ADD`, `SUB`, `SLL`, `SLT`, `SLTU`, `XOR`, `SRL`, `SRA`, `OR`, `AND`

**M extension: multiply / divide (8)**
`MUL`, `MULH`, `MULHSU`, `MULHU`, `DIV`, `DIVU`, `REM`, `REMU`

**Control transfer (8)**
`JAL`, `JALR`, `BEQ`, `BNE`, `BLT`, `BGE`, `BLTU`, `BGEU`

**Loads (5)**
`LB`, `LH`, `LW`, `LBU`, `LHU`

**Stores (3)**
`SB`, `SH`, `SW`

**Upper-immediate (2)**
`LUI`, `AUIPC`

**F extension: load / store (2)**
`FLW`, `FSW`

**F extension: arithmetic (9)**
`FADD.S`, `FSUB.S`, `FMUL.S`, `FDIV.S`, `FSQRT.S`, `FMADD.S`, `FMSUB.S`, `FNMSUB.S`, `FNMADD.S`

**F extension: sign injection, min / max, compare, classify (9)**
`FSGNJ.S`, `FSGNJN.S`, `FSGNJX.S`, `FMIN.S`, `FMAX.S`, `FEQ.S`, `FLT.S`, `FLE.S`, `FCLASS.S`

**F extension: conversions and moves (6)**
`FCVT.W.S`, `FCVT.WU.S`, `FCVT.S.W`, `FCVT.S.WU`, `FMV.X.W`, `FMV.W.X`

**Zicsr (6)**
`CSRRW`, `CSRRS`, `CSRRC`, `CSRRWI`, `CSRRSI`, `CSRRCI`

The division and remainder edge cases follow the RISC-V specification: divide-by-zero returns all ones for `DIV`/`DIVU` and the dividend for `REM`/`REMU`, and the signed overflow case `INT_MIN / -1` returns `INT_MIN` with a remainder of zero. Each case is checked explicitly by `MulDiv_tb`.

Sub-word load extraction (sign/zero extension) and sub-word store merging are performed inside the data-cache controller, operating on the cached 256-bit block (Section 6.3).

### 2.1 Instruction encoding

The complete 32-bit encoding of every supported instruction, field by field. `rm` is the rounding mode (Section 8.6), `shamt` the shift amount and `uimm` a 5-bit unsigned immediate.

| ISA | Instruction | 31–25 | 24–20 | 19–15 | 14–12 | 11–7 | 6–0 (opcode) |
|---|---|---|---|---|---|---|---|
| RV32I | `LUI` | imm[31:25] | imm[24:20] | imm[19:15] | imm[14:12] | rd | `0110111` |
| RV32I | `AUIPC` | imm[31:25] | imm[24:20] | imm[19:15] | imm[14:12] | rd | `0010111` |
| RV32I | `JAL` | imm[20\|10:5] | imm[4:1\|11] | imm[19:15] | imm[14:12] | rd | `1101111` |
| RV32I | `JALR` | imm[11:5] | imm[4:0] | rs1 | `000` | rd | `1100111` |
| RV32I | `BEQ` | imm[12\|10:5] | rs2 | rs1 | `000` | imm[4:1\|11] | `1100011` |
| RV32I | `BNE` | imm[12\|10:5] | rs2 | rs1 | `001` | imm[4:1\|11] | `1100011` |
| RV32I | `BLT` | imm[12\|10:5] | rs2 | rs1 | `100` | imm[4:1\|11] | `1100011` |
| RV32I | `BGE` | imm[12\|10:5] | rs2 | rs1 | `101` | imm[4:1\|11] | `1100011` |
| RV32I | `BLTU` | imm[12\|10:5] | rs2 | rs1 | `110` | imm[4:1\|11] | `1100011` |
| RV32I | `BGEU` | imm[12\|10:5] | rs2 | rs1 | `111` | imm[4:1\|11] | `1100011` |
| RV32I | `LB` | imm[11:5] | imm[4:0] | rs1 | `000` | rd | `0000011` |
| RV32I | `LH` | imm[11:5] | imm[4:0] | rs1 | `001` | rd | `0000011` |
| RV32I | `LW` | imm[11:5] | imm[4:0] | rs1 | `010` | rd | `0000011` |
| RV32I | `LBU` | imm[11:5] | imm[4:0] | rs1 | `100` | rd | `0000011` |
| RV32I | `LHU` | imm[11:5] | imm[4:0] | rs1 | `101` | rd | `0000011` |
| RV32I | `SB` | imm[11:5] | rs2 | rs1 | `000` | imm[4:0] | `0100011` |
| RV32I | `SH` | imm[11:5] | rs2 | rs1 | `001` | imm[4:0] | `0100011` |
| RV32I | `SW` | imm[11:5] | rs2 | rs1 | `010` | imm[4:0] | `0100011` |
| RV32I | `ADDI` | imm[11:5] | imm[4:0] | rs1 | `000` | rd | `0010011` |
| RV32I | `SLTI` | imm[11:5] | imm[4:0] | rs1 | `010` | rd | `0010011` |
| RV32I | `SLTIU` | imm[11:5] | imm[4:0] | rs1 | `011` | rd | `0010011` |
| RV32I | `XORI` | imm[11:5] | imm[4:0] | rs1 | `100` | rd | `0010011` |
| RV32I | `ORI` | imm[11:5] | imm[4:0] | rs1 | `110` | rd | `0010011` |
| RV32I | `ANDI` | imm[11:5] | imm[4:0] | rs1 | `111` | rd | `0010011` |
| RV32I | `SLLI` | `0000000` | shamt | rs1 | `001` | rd | `0010011` |
| RV32I | `SRLI` | `0000000` | shamt | rs1 | `101` | rd | `0010011` |
| RV32I | `SRAI` | `0100000` | shamt | rs1 | `101` | rd | `0010011` |
| RV32I | `ADD` | `0000000` | rs2 | rs1 | `000` | rd | `0110011` |
| RV32I | `SLL` | `0000000` | rs2 | rs1 | `001` | rd | `0110011` |
| RV32I | `SLT` | `0000000` | rs2 | rs1 | `010` | rd | `0110011` |
| RV32I | `SLTU` | `0000000` | rs2 | rs1 | `011` | rd | `0110011` |
| RV32I | `XOR` | `0000000` | rs2 | rs1 | `100` | rd | `0110011` |
| RV32I | `SRL` | `0000000` | rs2 | rs1 | `101` | rd | `0110011` |
| RV32I | `OR` | `0000000` | rs2 | rs1 | `110` | rd | `0110011` |
| RV32I | `AND` | `0000000` | rs2 | rs1 | `111` | rd | `0110011` |
| RV32I | `SUB` | `0100000` | rs2 | rs1 | `000` | rd | `0110011` |
| RV32I | `SRA` | `0100000` | rs2 | rs1 | `101` | rd | `0110011` |
| RV32M | `MUL` | `0000001` | rs2 | rs1 | `000` | rd | `0110011` |
| RV32M | `MULH` | `0000001` | rs2 | rs1 | `001` | rd | `0110011` |
| RV32M | `MULHSU` | `0000001` | rs2 | rs1 | `010` | rd | `0110011` |
| RV32M | `MULHU` | `0000001` | rs2 | rs1 | `011` | rd | `0110011` |
| RV32M | `DIV` | `0000001` | rs2 | rs1 | `100` | rd | `0110011` |
| RV32M | `DIVU` | `0000001` | rs2 | rs1 | `101` | rd | `0110011` |
| RV32M | `REM` | `0000001` | rs2 | rs1 | `110` | rd | `0110011` |
| RV32M | `REMU` | `0000001` | rs2 | rs1 | `111` | rd | `0110011` |
| RV32F | `FLW` | imm[11:5] | imm[4:0] | rs1 | `010` | rd | `0000111` |
| RV32F | `FSW` | imm[11:5] | rs2 | rs1 | `010` | imm[4:0] | `0100111` |
| RV32F | `FMADD.S` | rs3, `00` | rs2 | rs1 | rm | rd | `1000011` |
| RV32F | `FMSUB.S` | rs3, `00` | rs2 | rs1 | rm | rd | `1000111` |
| RV32F | `FNMSUB.S` | rs3, `00` | rs2 | rs1 | rm | rd | `1001011` |
| RV32F | `FNMADD.S` | rs3, `00` | rs2 | rs1 | rm | rd | `1001111` |
| RV32F | `FADD.S` | `0000000` | rs2 | rs1 | rm | rd | `1010011` |
| RV32F | `FSUB.S` | `0000100` | rs2 | rs1 | rm | rd | `1010011` |
| RV32F | `FMUL.S` | `0001000` | rs2 | rs1 | rm | rd | `1010011` |
| RV32F | `FDIV.S` | `0001100` | rs2 | rs1 | rm | rd | `1010011` |
| RV32F | `FSQRT.S` | `0101100` | `00000` | rs1 | rm | rd | `1010011` |
| RV32F | `FSGNJ.S` | `0010000` | rs2 | rs1 | `000` | rd | `1010011` |
| RV32F | `FSGNJN.S` | `0010000` | rs2 | rs1 | `001` | rd | `1010011` |
| RV32F | `FSGNJX.S` | `0010000` | rs2 | rs1 | `010` | rd | `1010011` |
| RV32F | `FMIN.S` | `0010100` | rs2 | rs1 | `000` | rd | `1010011` |
| RV32F | `FMAX.S` | `0010100` | rs2 | rs1 | `001` | rd | `1010011` |
| RV32F | `FLE.S` | `1010000` | rs2 | rs1 | `000` | rd | `1010011` |
| RV32F | `FLT.S` | `1010000` | rs2 | rs1 | `001` | rd | `1010011` |
| RV32F | `FEQ.S` | `1010000` | rs2 | rs1 | `010` | rd | `1010011` |
| RV32F | `FCVT.W.S` | `1100000` | `00000` | rs1 | rm | rd | `1010011` |
| RV32F | `FCVT.WU.S` | `1100000` | `00001` | rs1 | rm | rd | `1010011` |
| RV32F | `FCVT.S.W` | `1101000` | `00000` | rs1 | rm | rd | `1010011` |
| RV32F | `FCVT.S.WU` | `1101000` | `00001` | rs1 | rm | rd | `1010011` |
| RV32F | `FMV.X.W` | `1110000` | `00000` | rs1 | `000` | rd | `1010011` |
| RV32F | `FCLASS.S` | `1110000` | `00000` | rs1 | `001` | rd | `1010011` |
| RV32F | `FMV.W.X` | `1111000` | `00000` | rs1 | `000` | rd | `1010011` |
| Zicsr | `CSRRW` | csr[11:5] | csr[4:0] | rs1 | `001` | rd | `1110011` |
| Zicsr | `CSRRS` | csr[11:5] | csr[4:0] | rs1 | `010` | rd | `1110011` |
| Zicsr | `CSRRC` | csr[11:5] | csr[4:0] | rs1 | `011` | rd | `1110011` |
| Zicsr | `CSRRWI` | csr[11:5] | csr[4:0] | uimm | `101` | rd | `1110011` |
| Zicsr | `CSRRSI` | csr[11:5] | csr[4:0] | uimm | `110` | rd | `1110011` |
| Zicsr | `CSRRCI` | csr[11:5] | csr[4:0] | uimm | `111` | rd | `1110011` |
| custom | `HALT` | `1111111` | `11111` | `11111` | `111` | `11111` | `1111111` |

---

## 3. Immediate Data Generation

`immgen` reconstructs the sign-extended immediate for every instruction format from the raw instruction word using an opcode `casex`:

- **I-type** (`ADDI…`, loads including `FLW`, `JALR`): `{{21{i[31]}}, i[30:20]}`
- **S-type** (stores including `FSW`): `{{21{i[31]}}, i[30:25], i[11:7]}`
- **B-type** (branches): `{{20{i[31]}}, i[7], i[30:25], i[11:8], 1'b0}` (implicit LSB 0)
- **U-type** (`LUI`, `AUIPC`): `{i[31:12], 12'b0}`
- **J-type** (`JAL`): `{{12{i[31]}}, i[19:12], i[20], i[30:25], i[24:21], 1'b0}`

The B-type and J-type immediates carry an implicit zero in bit 0 because branch and jump targets are 2-byte aligned, which is why their encodings can cover twice the range of the raw immediate field. The unit is purely combinational and is checked against a golden sign-extension model over directed corner cases and 500 randomized vectors.

---

## 4. Why the fetch stage is split into two, but the memory stage is not

### 4.1 The instruction cache forces IF into two stages

The instruction cache SRAM (`icache_mem`) is a **synchronous-read** memory: the index is presented on one clock edge and the line comes out registered on the next. This is deliberate, since synchronous-read SRAM and FPGA block RAM behave this way, and it keeps the array read out of the combinational critical path.

The address the instruction cache needs is the program counter, and the PC is produced in the same front-end stage that consumes the fetched instruction. A single-cycle IF stage would therefore require either a combinational-read cache, which lengthens the critical path, or a stall on every fetch while the instruction arrives a cycle late. Splitting fetch resolves this:

- **IF1** presents `pc_current[9:5]` to the SRAM, launching the read, and computes `PC+4` for the next fetch.
- **IF2** receives the registered line one cycle later, performs tag comparison and hit detection in `icache_ctrl`, and delivers the instruction word.

The result is a fully pipelined front end that sustains one fetch per cycle from a synchronous-read cache, at the cost of one extra cycle of *fetch latency*, which manifests as a one-slot-deeper misprediction pipe rather than reduced throughput.

### 4.2 The memory stage does not need splitting

The data cache SRAM (`dcache_mem`) is also synchronous-read, so the same argument would appear to apply. It does not, because **the address for a load/store is produced one stage early, in EX**. The effective address `base + offset` is computed in EX, and the data cache is indexed with the *un-staged* value crossing the EX/MEM boundary:

```verilog
assign dcache_addr = fwrd_mux_rs1[9:0] + ImmData[9:0];   // ex_stage
assign dcache_index = dcache_addr[9:5];
```

The index needs only the low 10 bits of the address. It has its own short adder, so the cache does not wait for the full ALU and its result muxes. The ALU still computes the complete address, which is staged in EX/MEM.

The synchronous cache read is launched from EX and the line lands in MEM exactly when the controller requires it. EX serves the data cache in the same role IF1 serves the instruction cache: the stage that supplies the address a cycle early. That cycle is already provided by the existing EX/MEM boundary, so no additional MEM sub-stage is required. Splitting MEM would add pipeline depth, and therefore a deeper branch penalty, for no benefit.

The controller (`dcache_ctrl`) uses the *staged* address (`ALUResult_in`, from EX/MEM) for tag comparison and hit/miss logic, so the probe index (from EX) and the tag resolution (from EX/MEM) are correctly aligned across the boundary.

### 4.3 Branch resolution in MEM and its consequence

Branches are resolved in **MEM**, not EX. The comparator result `ALUResult[0]` is available at the end of EX, but the redirect is taken in MEM, where `mem_stage` computes `redirect_pc` and `mispredict`. The target itself is added and compared with the prediction in EX, in parallel with the ALU. This keeps branch operands on the same forwarding paths as ordinary ALU operands and unifies every PC redirect at a single point.

The cost is a deeper misprediction penalty: with a branch in MEM, the four younger instructions occupying EX, ID, IF2 and IF1 are on the wrong path and must be flushed, giving a **4-cycle** penalty per misprediction. This is why a dynamic branch predictor is valuable in this design; it targets the largest CPI adder in the machine (Section 7).

---

## 5. Hazards, forwarding, and interlocks

The pipeline resolves all read-after-write (RAW) data hazards by forwarding, and stalls only when the value does not exist yet: after a load, and for operations that take several cycles (Section 5.4). `forwardunit` decides the EX forwarding one cycle early, while the consumer is in ID; `hazardunit` produces the stall from register IDs pre-decoded in IF2, since branch flushes are generated in MEM (Section 7). Both compare 6-bit register IDs `{isFP, index}`, so everything below applies unchanged to FP registers, and an integer register is never confused with the FP register of the same number (Section 8.2). `rs3` of the fused multiply-add instructions has the same comparisons as `rs1` and `rs2` for all three hazards and for the load-use interlock.

### 5.1 The three forwarded hazards

The forwarding unit implements three distinct bypass paths.

**Selects decided in ID.** For hazards 1 and 2 the unit compares the source registers of the instruction in ID with the destination of the instruction in EX (it will be in EX/MEM next cycle) and with whatever enters MEM/WB next (the instruction in MEM, or a long result taking its free slot). The result is registered in ID/EX as one-hot selects, together with the PC, immediate or zero choice of the ALU inputs, so EX only has one AND-OR level in front of the ALU. A data-cache miss freezes ID/EX, EX/MEM and MEM/WB together, so the registered selects stay valid.

**Hazard 1: EX/MEM → EX (distance-1 RAW into an ALU operand).**
The producer is one instruction ahead, sitting in EX/MEM; its result is forwarded into the ALU input of the consumer in EX. Select bit `EX/MEM` of the one-hot select.

```asm
add  x1, x2, x3      # x1 produced, now in EX/MEM
sub  x4, x1, x5      # needs x1 in EX  ->  forward from EX/MEM
```

**Hazard 2: MEM/WB → EX (distance-2 RAW into an ALU operand).**
The producer is two instructions ahead and has reached MEM/WB; its result is forwarded into EX. Select bit `MEM/WB`. Hazard 1 takes priority over hazard 2 when both match, so the nearer and newer value wins.

```asm
add  x1, x2, x3      # x1 produced
or   x6, x7, x8      # unrelated filler
sub  x4, x1, x5      # x1 now in MEM/WB  ->  forward from MEM/WB
```

**Hazard 3: MEM/WB → ID (the write-back to decode bypass).**
The register file writes synchronously and reads asynchronously, so an instruction in ID reading a register being written by WB in the same cycle would otherwise read the stale value. The forwarding unit detects `MEM/WB.rd == IF/ID.rs1/rs2` and substitutes the write-back datum directly in ID.

```asm
add  x1, x2, x3      # I1
addi x6, x0, 1       # I2
addi x7, x0, 2       # I3
and  x4, x1, x5      # I4 is in ID the cycle I1 is in WB  ->  bypass into ID
```

**Store data needs no path of its own.** A store reads `rs2` in EX like any other operand. A store right after the load that produces its data waits one cycle in ID (Section 5.2) and then takes the value from MEM/WB in EX.

### 5.2 The load-use interlock (stall + bubble)

Forwarding cannot cover a load feeding an immediately dependent instruction, because the load's data is available only after MEM, too late to forward into the dependent instruction's EX. `hazardunit` detects this case:

```verilog
late_use = id_ex_memRE && (id_ex_rd != 0) &&
           (id_ex_rd == if_id_rs1 || id_ex_rd == if_id_rs2 || id_ex_rd == if_id_rs3);
```

The register IDs and the unit class it compares are pre-decoded in IF2 and travel in IF/ID, so `bubble` comes from registers through comparators only, not through the decoder. When asserted, `bubble` freezes the PC and the IF1/IF2 and IF/ID registers (a **stall**), and forces the control unit to emit a NOP into ID/EX (a **bubble**), delaying the dependent instruction by one cycle. After that cycle the load has reached MEM/WB and the value is supplied by ordinary forwarding.

```asm
lw   x1, 0(x2)       # load
add  x3, x1, x4      # dependent -> 1-cycle load-use bubble, then forwarded
```

Integer products and the `FPU` operations (float to integer conversion, compares, sign injection, min/max, class, moves) are ready at the same point as a load and use the same interlock. Every other one-cycle result is fully bypassed. The decoder marks which register fields an instruction really uses, so an immediate that happens to equal a pending register number does not stall.

### 5.3 Cache-miss stalls and squashed slots

| Event | Held | Why |
|---|---|---|
| Instruction-cache miss | PC, IF1/IF2, I-cache read output | ID and later stages keep moving; IF2 sends NOPs |
| Data-cache miss | every pipeline register, PC, I-cache read output | the missing instruction waits in MEM |

Three rules keep this correct:

- **MEM/WB is held on a data-cache miss.** The instruction waiting in EX may be using a value forwarded from WB. If MEM/WB moved on, that value would disappear before the instruction left EX.
- **The I-cache read output is held while IF2 is stalled.** Otherwise the synchronous SRAM would replace the line that IF2 still needs with the line of the next PC.
- **Squashed slots are marked by a valid bit in IF1/IF2.** The PC in a squashed slot is not cleared, it is just not used. With `valid = 0`, `icache_ctrl` outputs a NOP and starts no fetch, and the branch predictor makes no prediction.

A predicted-taken branch that waits in ID also needs care: the bubble sent ahead of it must not carry its `pred_taken` bit, or MEM would see a wrong prediction.

`programs/Stall_test.s` covers the three rules and the misprediction priority of Section 1.1, `programs/Jump_test.s` the last case.

### 5.4 Multi-cycle operations

Multiplication, division and floating-point arithmetic are too slow for a single EX cycle. Adding stages to the main pipeline would make every branch and load more expensive, and stalling EX for each of them would waste throughput. Instead, the pipeline stays at six stages, instructions are issued in order, and long operations finish in separate units, possibly out of order.

| Operations | Where | Result ready after | New operation every |
|---|---|---|---|
| ALU, CSR read | `alu`, `csrfile` in EX | 1 cycle | cycle |
| `MUL`, `MULH`, `MULHSU`, `MULHU` | `muladd`, stages EX and M2 | 2 cycles, like a load | cycle |
| FP compare, min/max, sign injection, classify, moves, float → integer | `FPU`, in MEM | 2 cycles, like a load | cycle |
| `FADD`, `FSUB`, `FMUL`, fused multiply-adds, integer → float | `muladd`, stages EX and M2 to M4 | 4 cycles | cycle |
| `FDIV`, `FSQRT` | `divsqrt`, then M2 to M4 of `muladd` | 23 cycles, special cases 6 | 21 cycles |
| `DIV`, `DIVU`, `REM`, `REMU` | `divsqrt` | 6 to 23 cycles, depending on the length of the quotient | same |

```
IF1 ─ IF2 ─ ID ─┬─ EX ──┬─ MEM ──────────────────────┬─ WB
                │       ├─ M2 ──┬─ M3 ─ M4 ──────────┤
                │       │  ▲    └─ MUL, to MEM       │     <- a free slot in MEM/WB
                │       │  └── FDIV, FSQRT ──┐       │
                │       └─ divsqrt (iterative) ──────┘
```

**Free-slot write-back.** A finished long result needs the register file for one cycle. It is written into MEM/WB whenever the instruction in MEM writes no register itself (a store, a branch, a bubble, or a long operation passing through), so the core needs neither a second write port nor new forwarding paths:

```verilog
assign ma_leaves  = ma_valid[2] && !regWE_EXMEM;
assign div_leaves = div_done && !div_FP && !regWE_EXMEM && !ma_valid[2];
```

Until then the result waits in M4 or in the divider. A floating-point quotient or root does not go to MEM/WB directly: it enters M2 of `muladd`, where it is normalised and rounded like any other result, so the core has only one rounding unit.

**Interlocks.** `hazardunit` compares the register IDs directly with the operations in flight; there is no scoreboard. It holds an instruction in ID in these cases:

| Case | Released |
|---|---|
| A source register is the destination of a long operation (RAW) | when the result moves to MEM/WB, it is then forwarded to EX |
| The destination is the same as that of a long operation (WAW) | same |
| `MUL` or an FP arithmetic operation while M2 to M4 are all waiting | when M4 is written |
| A division or square root while `divsqrt` is busy | when its result leaves the unit |
| A CSR instruction while FP flags are still missing | when all of them are in `fcsr` |

**Why nothing has to be flushed.** An operation enters a unit only when its instruction leaves EX, and at that point any older branch is already resolving in MEM. Everything inside the units is therefore on the correct path. Finishing out of order is safe because RISC-V floating-point operations never trap; they only set flags. On a data-cache miss EX and ID are frozen, but the units keep working.

---

## 6. Memory hierarchy: direct-mapped L1 caches

Both L1 caches are **1 KB, direct-mapped, with 32-byte (8-word) blocks**, giving **32 lines**, and sit in front of 8 KB backing memories. The instruction cache is read-only; the data cache is **write-back with write-allocate**.

Each cache consists of two cooperating modules: a **synchronous-read SRAM** holding the lines (`icache_mem` / `dcache_mem`), and a **controller FSM** (`icache_ctrl` / `dcache_ctrl`) that performs tag comparison, drives the hit/miss decision, sequences refills and evictions, and produces the stall signal.

### 6.1 Geometry and address decomposition

With a 1 KB cache and 32-byte blocks:

```
lines = cache_size / block_size = 1024 / 32 = 32          -> 5 index bits
block = 32 B = 8 words x 4 B     -> 3 word-offset bits + 2 byte-offset bits
backing memory = 8 KB            -> 13 address bits [12:0]
tag = remaining high bits        -> [12:10]  (3 bits)
```

An address is split as:

```
 12      10 9        5 4    2 1   0
+----------+----------+------+-----+
|  tag(3)  | index(5) | word | byte|
+----------+----------+------+-----+
```

Because the backing memory (8 KB) is eight times the cache (1 KB), each of the 32 lines can hold any of `8 KB / 1 KB = 8` distinct blocks, that is, 8 possible tag values per index. Two addresses map to the same line exactly when they share `addr[9:5]` and differ in `addr[12:10]`; the data-cache test programs use this property to force conflict misses and dirty evictions.

Cache line formats:

- **I-cache line, 260 bits:** `{ valid(1), tag(3), data(256) }`; the 256-bit data field across 32 lines is exactly 1 KB of instructions.
- **D-cache line, 261 bits:** `{ valid(1), dirty(1), tag(3), data(256) }`. The extra **dirty** bit is what makes the write-back policy possible.

The valid bits are a separate register, and only they are cleared by reset. Tag, dirty bit and data are an array without reset, which can be a RAM macro or, on an FPGA, LUT RAM.

Both SRAMs are synchronous-read with a **write-first bypass**: if the same index is written and read on one edge, the read returns the just-written line. This is required by the refill sequence, since it guarantees a block written into a line during a refill is visible to the next access to that line without an additional cycle, so the fill and the resume overlap rather than serialize.

### 6.2 Instruction cache: controller, states, and data flow

`icache_ctrl` is a three-state FSM: **NORUN → IDLE → REFILL**. Its combinational block derives, every cycle, the block-aligned fetch address (`block_base_addr = {pc[31:5], 5'b0}`), the requested word offset (`pc[4:2]`), the tag (`pc[12:10]`), and `hit = valid_cache && (tag_cache == pc[12:10])`. Its outputs are `Instr` (the word handed to decode), `cache_miss` (the front-end stall), `imemRE` and `imem_addr` (the backing-memory read request), and the cache-write group `cacheWE` / `cache_wr_index` / `cache_refill`. A slot with `valid = 0` (Section 5.3) keeps the FSM in IDLE and produces a NOP.

**NORUN** is entered on reset and lasts one cycle. It guarantees the first state the controller acts in is IDLE rather than REFILL, preventing the controller from writing the undefined line the SRAM emits on the first cycle. It drives `Instr = NOP`, `cache_miss = 0`, `imemRE = 0`, `cacheWE = 0`, then advances unconditionally to IDLE.

**Fetch that hits (zero stall).**

1. *Cycle T (IF1).* `pc_current` is the address being fetched. `icache_mem` is indexed with `pc_current[9:5]`, launching the synchronous read. The PC advances to `PC+4`, or to a redirect/prediction target, for the next cycle.
2. *Cycle T+1 (IF2).* The SRAM presents the registered line on `cache_data` and `icache_ctrl` is in **IDLE**. On a hit it selects the requested word from the 8-word line, `Instr = block_cache[pc[4:2]*32 +: 32]`, drives `cache_miss = 0`, `imemRE = 0`, `cacheWE = 0`, and the instruction is latched into IF/ID at the end of the cycle. The FSM remains in IDLE. No stall is incurred, and fetch sustains one instruction per cycle.

**Fetch that misses (one stall cycle).**

1. *Cycle T (IF1).* As above: the SRAM is indexed with `pc_current[9:5]` and the read is launched.
2. *Cycle T+1 (IF2), IDLE, `hit == 0`.* The controller cannot supply the instruction, so it injects a NOP (`Instr = NOP`) into decode and asserts **`cache_miss = 1`**. That stall freezes the PC and the IF1/IF2 and IF/ID registers via `halt_pc`/`stall`, so no younger fetch is lost. It simultaneously asserts **`imemRE = 1`** and drives **`imem_addr = block_base_addr`**, launching a read of the full 32-byte block from `instrmem`. The FSM transitions **IDLE → REFILL**.
3. *Cycle T+2 (IF2), REFILL.* `instrmem` presents the 256-bit block on `imem_data`. The controller performs two actions in the same cycle. First it forwards the requested word directly to decode, `Instr = imem_data[pc[4:2]*32 +: 32]`, and drops `cache_miss = 0`, so the missing instruction is delivered without waiting for the fill to complete. Second it asserts **`cacheWE = 1`**, `cache_wr_index = pc[9:5]` and `cache_refill = {1'b1, tag, imem_data}`, so the line is written into `icache_mem` on the next edge. The write-first bypass makes the block resident and visible immediately afterward. The FSM returns **REFILL → IDLE**.

The net cost of an instruction-cache miss is therefore **one stall cycle**, the IDLE-miss cycle; the REFILL cycle performs useful work, delivering the instruction and installing the line in parallel. Every subsequent fetch landing in the same 32-byte block hits, which is where the 8-word block size pays off: one compulsory miss covers up to seven neighbouring hits.

### 6.3 Data cache: controller, states, and data flow (write-back / write-allocate)

`dcache_ctrl` is a four-state FSM: **NORUN → IDLE → {EVICT, REFILL}**, implementing write-back with write-allocate. Its combinational block decomposes the staged address (`addr = ALUResult_in`) into `tag_addr = addr[12:10]`, `index_addr = addr[9:5]`, `word_offset = addr[4:2]` and `byte_offset = addr[1:0]`, and derives `block_base_addr` (the requested block, aligned) and `evict_addr = {tag_cache, index_addr, 5'b0}` (the victim's own aligned address). From the resident line it takes `valid_cache`, `dirty_cache` and `tag_cache`, and from those forms `hit = valid_cache && (tag_cache == tag_addr)` and `evict = valid_cache && dirty_cache`. `mem_op = dmemRE_in || dmemWE_in`.

Two helper functions perform the narrow-access work. `load_data(block, word, byte, mode)` extracts and sign- or zero-extends the addressed byte, half-word or word for `LB`/`LH`/`LW`/`LBU`/`LHU`. `write_block(block, word, byte, mode, store_data)` splices the new byte, half-word or word into the correct lane of a 256-bit block for `SB`/`SH`/`SW`, a read-modify-write on the block. The backing DRAM (`dmem`) sees only whole 256-bit block transfers; all sub-word handling resides in the controller.

A store's data (`st_fwrd_data`) is captured into **`st_fwrd_data_latch`** while the FSM is in IDLE, so the value to be written survives a multi-cycle miss sequence and remains available to `write_block` during REFILL.

The controller outputs are `data` (the load result forwarded toward WB), `cache_miss` (the pipeline stall), `dmemRE_out` / `dmemWE_out` / `dmem_addr` / `dmem_wr_data` (the backing-memory access), and the cache-write group `cacheWE` / `cache_wr_index` / `cache_refill`.

**Read hit (zero stall).**

1. *Cycle T (EX).* EX computes `addr = base + offset`. `dcache_mem` is indexed with the un-staged bits `addr[9:5]`, launching the synchronous read a cycle early.
2. *Cycle T+1 (MEM), IDLE, `mem_op & hit`.* The line is present on `cache_data`. For a read (`dmemRE_in`) the controller drives `cacheWE = 0` and `dmemRE_out = dmemWE_out = 0`, leaving the DRAM untouched, and produces `data = load_data(block_cache, word_offset, byte_offset, dmemMode)` with `cache_miss = 0`. The value flows `data → memData → wr_data → MEM/WB`. The FSM remains in IDLE.

**Write hit (zero stall, sets dirty).**

1. The EX probe is as above.
2. *Cycle T+1 (MEM), IDLE, `mem_op & hit`, write.* The controller asserts **`cacheWE = 1`** and builds the merged line `cache_refill = {valid=1, dirty=1, tag_addr, write_block(block_cache, …, st_fwrd_data)}`, marking it **dirty**. On the next edge `dcache_mem` writes that line at `cache_wr_index = index_addr`. The DRAM is not accessed: under write-back a store hit mutates only the cached copy, and the backing memory is updated only when the line is evicted. `cache_miss = 0`, so no stall occurs.

**Clean miss: write-allocate refill (one stall cycle).** Clean here means the resident line is either invalid, or valid with a different tag but not dirty, so nothing must be written back before refilling.

1. *Cycle T+1 (MEM), IDLE, `mem_op & !hit & !evict`.* Assert **`cache_miss = 1`** to stall, hold `cacheWE = 0`, assert **`dmemRE_out = 1`** with `dmem_addr = block_base_addr`, launching a read of the requested block from DRAM. The store data is latched into `st_fwrd_data_latch`. FSM **IDLE → REFILL**.
2. *Cycle T+2 (MEM), REFILL.* `block_dmem` holds the block. Drop `cache_miss = 0` and assert **`cacheWE = 1`**. On a **read** miss, `data = load_data(block_dmem, …)` is forwarded to WB and `cache_refill = {1, 0, tag_addr, block_dmem}` installs the line **clean**. On a **write** miss, write-allocate applies: `cache_refill = {1, 1, tag_addr, write_block(block_dmem, …, st_fwrd_data_latch)}` installs the block with the store already merged and the line marked **dirty**. FSM **REFILL → IDLE**. Cost: **1 stall cycle**.

**Dirty miss: evict then refill (two stall cycles).** The resident line is valid and dirty, so its contents must be written back before its slot can be reused.

1. *Cycle T+1 (MEM), IDLE, `mem_op & !hit & evict`.* Assert **`cache_miss = 1`** and begin the write-back: **`dmemWE_out = 1`**, `dmem_addr = evict_addr` (the victim's aligned address), `dmem_wr_data = block_cache`, so the whole dirty block is written to DRAM on the coming edge. `dmemRE_out = 0`. Store data is latched. FSM **IDLE → EVICT**.
2. *Cycle T+2 (MEM), EVICT.* The victim has been written back. `cache_miss` remains 1, holding the stall. The DRAM is turned around to fetch the wanted block: **`dmemRE_out = 1`**, `dmem_addr = block_base_addr`, `dmemWE_out = 0`. FSM **EVICT → REFILL**.
3. *Cycle T+3 (MEM), REFILL.* Identical to the clean-miss REFILL: forward the load result on a read or merge the store on a write, install the line with `cacheWE = 1` (clean for a read, dirty for a write), and drop `cache_miss = 0`. FSM **REFILL → IDLE**. Cost: **2 stall cycles**, the IDLE-miss and EVICT cycles.

Throughout a multi-cycle miss, the offending load/store is held in MEM by `cache_miss`, which stalls every upstream stage. Because the D-cache index comes from the frozen EX result, the same line is re-probed each cycle, so the controller observes a stable `cache_data` / `hit` / `evict` picture. MEM/WB is held as well (Section 5.3). It writes the same value to the same register again until the miss is over, and the stalled instruction enters it only then.

### 6.4 Backing-memory latency

The backing memories (`instrmem`, `dmem`) are modeled as single-cycle behavioral arrays, so the miss penalties above (1 to 2 cycles) reflect only the controller's FSM transition overhead rather than a realistic DRAM latency of tens to hundreds of cycles. The cache structure (tags, valid and dirty bits, block granularity, write-back with write-allocate, and eviction) is complete; only the DRAM timing is idealized. The AMAT analysis in Section 9 is expressed so a realistic penalty can be substituted directly.

---

## 7. Dynamic branch prediction: Gshare + Branch Target Buffer (BTB)

Because branches resolve in MEM, a misprediction costs a 4-cycle flush. To recover most of that cost, the core predicts branch **direction** and **target** in the fetch stage and flushes only when the prediction proves wrong. Two structures cooperate, wrapped by `branch_predictor`:

- **Gshare** (`gshare`) supplies the **direction**: whether a conditional branch will be taken.
- **Branch Target Buffer / BTB** (`btb`) supplies **recognition and target**: whether the PC being fetched is a known control-transfer instruction, and if so, its destination.

Neither structure is sufficient alone. The BTB provides the address to redirect to, which is required before any redirect can occur, while Gshare provides the taken/not-taken decision for conditional branches. A prediction fires only when both indicate a taken transfer.

### 7.1 Gshare: GHR and PHT

- **GHR (Global History Register), 10 bits.** A shift register holding the outcomes (1 = taken, 0 = not-taken) of the last 10 committed conditional branches. Global history allows the predictor to learn correlations between distinct branches, where the outcome of recent branches is predictive of the current one.
- **PHT (Pattern History Table), 1024 entries of 2-bit saturating counters** (2^10 entries, 2048 bits). Each counter encodes a confidence level: `00` strongly not-taken, `01` weakly not-taken, `10` weakly taken, `11` strongly taken. The MSB is the prediction. The two-bit hysteresis means a single anomalous outcome, such as the one non-taken iteration at a loop exit, does not immediately invert a well-established prediction. Counters reset to `01`, weakly not-taken, so an unseen branch predicts not-taken, matching the sequential fall-through default.
- **Index:** `pht_index = GHR ^ pc[11:2]`. XOR-ing global history with the branch address, the gshare hash, distributes different (history, PC) contexts across different counters, preventing two branches, or the same branch under two different histories, from aliasing onto and thrashing a single counter. `pc[11:2]` is used because instructions are 4-byte aligned, so `pc[1:0]` is always zero and carries no information.
- **Prediction output:** `pht_taken = PHT[pht_index][1]`, a purely combinational read. The whole 2-bit counter travels down the pipeline with the branch, as `pht_index = {counter, index}`.

### 7.2 Branch Target Buffer: recognition and target

The BTB is a small tagged cache of control-transfer instructions. Each of its **32 entries** holds `{ valid, tag(8), target(30) }`, that is 39 bits per entry, 156 B of total storage.

- **Index** `pc[6:2]` selects one of 32 entries; **tag** `pc[14:7]` is stored and compared, giving `hit = valid[index] && (tag[index] == pc[14:7])`. The program memory is 8 KB, so 8 tag bits identify every instruction in it. In a larger memory two branches 32 KB apart could share an entry. That would cost a misprediction, never a wrong result, because the target is compared in EX and the kind of instruction is not taken from the BTB.
- **The kind of instruction comes from the instruction itself.** IF2 has the fetched word and derives `is_jump` (`JAL`, `JALR`) and `is_branch` from its opcode. A jump is predicted taken on every BTB hit, a branch only if its PHT counter says so. Any other instruction is never predicted taken, whatever the BTB holds.
- **`target`** is the resolved destination: `PC + imm` for a taken branch or `JAL`, `rs1 + imm` for a `JALR`. Targets are word aligned, so bits 1:0 are not stored.

### 7.3 Prediction data flow (IF2)

The predictor is instantiated at the top level but driven by the **IF2** program counter (`pc_IF1IF2`), so a prediction is produced in IF2 for the instruction being fetched there. The combinational prediction is:

```verilog
taken      = enable_bp && btb_hit && (is_jump || (is_branch && pht_taken));
target_out = {btb_target, 2'b00};
```

with `enable_bp = !cache_miss && !bubble_HU && valid_IF1IF2` gating the predictor off during any stall, so it never redirects a frozen front end. A taken prediction proceeds as follows:

1. *Cycle T (IF1).* PC = A is being fetched from the instruction cache.
2. *Cycle T+1 (IF2).* `pc_IF1IF2 = A`. In parallel, Gshare computes `pht_index = GHR ^ A[11:2]` and reads `pht_taken`, while the BTB indexes `A[6:2]`, compares its tag against `A[14:7]`, and produces `btb_hit` and `btb_target`, and the instruction word gives `is_jump` and `is_branch`. If this resolves to `taken`, meaning a BTB hit on a jump or on a PHT-taken branch, three actions occur simultaneously:
- **The PC is redirected.** `predict_taken` and `predict_target = btb_target` feed IF1's next-PC mux, so the fetch in cycle T+2 is the predicted target rather than `A+4`.
- **The wrong-path fetch is squashed.** IF1 had already fetched `A+4` sequentially during cycle T+1, and that instruction lies on the wrong path. `predict_squash` flushes the IF1/IF2 register and clears its valid bit, and the instruction cache clears the valid bit of its output on the `predict_taken` cycle so no stale sequential word reaches decode. This costs exactly **one bubble**.
- **The prediction is recorded for later checking.** `pred_taken`, `pred_target` and `pht_index`, the counter that produced the decision, are latched into IF/ID alongside branch A and threaded down the pipeline.

If the prediction is not-taken, whether from a BTB miss or a conditional whose counter reads not-taken, nothing is redirected or squashed, `pred_taken = 0`, and fetch continues sequentially at zero cost.

The next-PC priority in IF1, `mispredict > predict_taken > PC+4`, guarantees that when MEM signals a correct-path redirect in the same cycle IF2 makes a speculative prediction, the older and known-correct MEM redirect wins.

### 7.4 Resolution and update data flow (MEM)

While the instruction is in EX, one adder forms its target and a comparator checks the predicted one:

```verilog
base      = (pcSEL == 01) ? rs1 : pc;               // JALR, or branch and JAL
target    = (base + ImmData) & ~1;
target_ok = (base + ImmData) == pred_target;        // without waiting for the adder
```

The comparison needs no carry chain. For a sum that equals `pred_target`, the carry into each bit can be computed from the operand bits and the bit of `pred_target` just below, so each bit is checked on its own and the results are ANDed.

When the control instruction reaches MEM its operands have passed through the ALU, so the true outcome is available:

```verilog
is_ctrl      = pcSEL != 00;                              // branch, JAL, JALR
branch_taken = (pcSEL==11) ? ALUResult[0] : is_ctrl;     // jumps always taken
mispredict   = pred_taken ? !(branch_taken && target_ok) : branch_taken;
redirect_pc  = branch_taken ? target : pc + 4;
```

An instruction predicted not-taken went wrong if it is taken. One predicted taken went wrong if it is not taken or if its target differs, for example a return to another caller. Only three bits decide this in MEM, no 32-bit comparison. On `mispredict`, `flush_MEM` squashes the four wrong-path instructions in IF1/IF2, IF/ID, ID/EX and EX/MEM, and IF1's PC is redirected to `redirect_pc`. On a correct prediction nothing is flushed and the speculative path continues.

Any control instruction that reaches MEM is on the correct path, since an older misprediction would have flushed it earlier, so it always trains the predictor. The two structures are trained on **different conditions**:

- **PHT and GHR update only for conditional branches** (`update_en && update_is_cond`). The counter carried with the branch is saturating-incremented if `branch_taken` and decremented otherwise and written back, and `branch_taken` is shifted into the GHR (`GHR <= {GHR[8:0], branch_taken}`). Unconditional jumps carry no directional information and are excluded from the history, since shifting them into the GHR would add noise to conditional-branch prediction.
- **The BTB installs on any taken control transfer** (`update_btb = branch_taken`). Taken branches, `JAL`s and `JALR`s all deposit `{valid=1, tag=update_pc[14:7], target}` at `update_pc[6:2]`. A branch that is never taken never enters the BTB, so it never predicts taken and never consumes an entry.

### 7.5 Committed history and the threaded PHT index

The GHR is **committed** rather than speculative: it advances only when a branch resolves in MEM, in program order. This removes an entire class of complexity, since there is no speculative-history checkpoint to snapshot and no repair to perform on a misprediction; the flushed younger instructions never reached MEM and therefore never modified the GHR. The trade-off is slightly staler history at prediction time in exchange for a simpler and verifiable update path.

Committed history creates one subtlety the design must handle. Between the cycle a branch is predicted (IF2) and the cycle it commits (MEM), a span of several cycles, the GHR can change because older branches ahead of it in the pipeline commit in the interim. Recomputing the index from the GHR value present at commit would therefore train the wrong counter. For this reason `pht_index` is captured at prediction time and threaded down the pipeline with the branch, so the MEM-stage update writes back to the counter that produced the prediction regardless of how the GHR has since moved. This threaded index is what makes committed-history Gshare correct in a pipeline with a multi-cycle predict-to-commit distance.

### 7.6 Cycle-behavior summary

| Event | Penalty |
|---|---|
| Correct not-taken prediction | 0 bubbles |
| Correct taken prediction (BTB hit + PHT taken, correct) | 1 bubble |
| Any misprediction (wrong direction, wrong/stale target, or cold branch) | 4-cycle flush |

Cold branches and returns, specifically a `JALR` whose target changes per call, are the main residual mispredictors. A Return Address Stack is the natural next structure to add.

---

## 8. Floating-point extension (RV32F)

The core executes all 26 RV32F instructions in IEEE 754 single precision (binary32), with all five RISC-V rounding modes, subnormal numbers and exception flags in hardware. Floating-point instructions are fetched, decoded and issued by the same six-stage pipeline as the integer ones.

### 8.1 How floating point fits into the pipeline

Four additions make this work:

- a **floating-point register file** (`fregfile`, `f0`–`f31`) next to the integer file in ID;
- a combinational **`FPU`** in MEM, beside the data cache, for the simple operations;
- two **multi-cycle units** for the arithmetic, `muladd` and `divsqrt`, both shared with the integer M extension;
- **6-bit register IDs** that let the existing forwarding and hazard logic tell `x5` and `f5` apart.

<p align="center">
  <a href="images/f_extension.svg"><img src="images/f_extension.png" alt="Floating-point path: register files and forwarding in ID, start logic and CSR file in EX, the FPU in MEM, the steps of muladd and divsqrt, the free-slot write-back, and a cycle-by-cycle example" width="900"></a>
</p>

**Top of the figure: the pipeline.** In ID, `controlunit` turns the instruction into a 5-bit `fpOp`, the rounding mode `rm` and `exUnit`, the unit that will execute it. Both register files are read, and the `rs1FP`/`rs2FP` muxes pick the integer or floating-point value. In EX, the start logic sends arithmetic operations into their unit at the moment the instruction leaves the stage. The simple operations continue to MEM and are executed there by the `FPU`.

**Middle: the multi-cycle units.** Each `muladd` box is one clock cycle, separated by pipeline registers. `divsqrt` is drawn as its state machine, with the loop on ITER. The box on the right decides when a finished result may take a free slot in MEM/WB (Section 5.4).

**Bottom: an example**, taken from a simulation of the RTL. An `FMUL` and an independent `FADD` overlap in `muladd` while three `ADDI`s flow past them. The `FMUL` result is ready in cycle 5, but the `ADDI`s are using the write port, so it waits until cycle 8. The last `FADD` needs both results and is held in ID until the second one can be forwarded.

### 8.2 Register files and 6-bit register IDs

Every register ID in the pipeline is `{isFP, index}`:

```verilog
assign rd_reg  = {rdFP,  Instr[11:7]};
assign rs1_out = {rs1FP, Instr[19:15]};
assign rs2_out = {rs2FP, Instr[24:20]};
assign rs3_out = rs3FP ? {1'b1, Instr[31:27]} : 6'b0;
```

`forwardunit` and `hazardunit` compare these IDs as a whole. The same rules that handle integer registers are then correct for floating point as well:

- **No aliasing.** `x5` is `000101` and `f5` is `100101`, so an integer result is never forwarded into a floating-point operand, or the other way round.
- **`f0` is an ordinary register.** The `rd != 0` guard excludes only integer `x0` (`000000`); `f0` (`100000`) is written and forwarded like any other.
- **Loads and stores need nothing new.** `FLW` followed by a use of its register gets the same one-cycle bubble as `LW`, and `FSW` receives forwarded store data like `SW`.

```asm
fmv.w.x  f5, t0        # f5 = 3.0
addi     x5, x0, 0x123 # same index, integer file: NOT forwarded into f5
fadd.s   f6, f5, f5    # reads f5 = 3.0 -> 6.0
```

Only the fused multiply-adds read three registers. They are the reason for the third read port of `fregfile` and for one more set of comparators on `rs3`. In all other instructions the `rs3` ID is 0, the ID of `x0`, which never matches, so no false stall can occur.

The select bits `rdFP`, `rs1FP` and `rs2FP` are decoded from the instruction alone and must not depend on `bubble`. They are part of the IDs that the hazard unit compares to produce `bubble`, so gating them with it would close a combinational loop.

### 8.3 `FPU`: compares, conversions to integer and moves

<p align="center">
  <a href="images/fpu.svg"><img src="images/fpu.png" alt="Inside the combinational FPU: float to integer shifter, operand classification, conversion rounding, compare, min/max, FCLASS, sign injection and moves in parallel, a result mux and the flag logic" width="900"></a>
</p>

The `FPU` handles every operation that needs neither the multiplier-adder nor the divider. It is purely combinational and works in MEM on operands from EX/MEM. All operations are computed in parallel, and `fpOp` selects one result, which joins the pipeline at the same point as load data. A dependent instruction therefore waits one cycle, exactly as after a load.

- **Classification** marks NaN, signalling NaN, ±∞, ±0 and subnormal operands once, for all the other blocks.
- **Sign injection** works on the raw bits, so NaN payloads pass through unchanged. `FMV.S`, `FNEG.S` and `FABS.S` are special cases of it.
- **`FEQ` / `FLT` / `FLE`** return 0 if either operand is NaN and treat `+0` and `−0` as equal.
- **`FMIN` / `FMAX`** order `−0` below `+0`, return the other operand if one input is NaN, and the canonical NaN if both are.
- **`FCLASS`** returns the RISC-V 10-bit one-hot mask.
- **`FCVT.W.S` / `FCVT.WU.S`** shift the significand right to separate the integer part from the guard and sticky bits, round, and saturate if the value does not fit:

| Input | `FCVT.W.S` | `FCVT.WU.S` |
|---|---|---|
| NaN, +∞ or too large | `0x7FFFFFFF` | `0xFFFFFFFF` |
| −∞ or too negative | `0x80000000` | `0` |
| any other negative value | two's complement | `0` |

### 8.4 `muladd`: multiplier and fused multiply-add

Addition, multiplication and the conversion from integer are all special cases of `A × B + C`, so a single four-stage pipeline handles every one of them:

| Operation | Computed as |
|---|---|
| `FMADD`, `FMSUB`, `FNMSUB`, `FNMADD` | `±(A × B) ± C` |
| `FADD`, `FSUB` | `A × 1 ± B` |
| `FMUL` | `A × B + 0` |
| `FCVT.S.W`, `FCVT.S.WU` | `A × 1 + 0`, with the sign handled separately |
| `FDIV`, `FSQRT` | the quotient or root enters M2 in place of the product, for normalising and rounding |
| `MUL`, `MULH`, `MULHSU`, `MULHU` | the first two stages only |

| Stage | Work |
|---|---|
| EX | radix-4 Booth partial products of a 33 × 33 signed multiplier, reduced by carry-save adders; exponents and special cases |
| M2 | the addend is shifted into line with the product, and both are added with one carry-propagate addition; integer products are ready here |
| M3 | leading-zero count and normalising shift |
| M4 | rounding, overflow and flags |

The multiplier is 33 bits wide so that one array covers signed, unsigned and mixed integer products as well as the 24-bit significands. The product is never completed on its own: it stays in carry-save form until the addend joins it, which saves a full carry chain.

**Why the multiply-add has to be fused.** `A × B + C` must behave as if it were computed exactly and rounded once. A separate multiplication and addition would round twice: `(1 + 2^-23)² − (1 + 2^-22)` would give 0 instead of the correct `2^-46`. `muladd` therefore keeps all 48 bits of the product and aligns the addend across a 77-bit window around it, plus one sticky bit:

```
 bit 76                   53 52 51 50                                3 2   0
    [ C, shift amount 0     ][ gap ][ exact product of A and B        ][   ]
      └──► C is shifted right by 0 to 77 places, bits leaving the window feed sticky
```

If `C` is so much larger than the product that it would have to move left, the window follows `C`, and the product only matters through its sticky bit.

### 8.5 `divsqrt`: divider and square root

One iterative datapath handles `DIV`, `DIVU`, `REM`, `REMU`, `FDIV` and `FSQRT`. It is a radix-2 **SRT** recurrence: each result digit is 1, 0 or −1, and the remainder `w` is kept in carry-save form, so a step contains no full-width carry chain.

| | Next remainder |
|---|---|
| division | `2w − digit × divisor` |
| square root | `2w − digit × (2 × root + digit × K)`, `K` is the weight of the digit |

- **Digit selection** looks at only the top five bits of the remainder. An estimate is enough, because a digit chosen slightly too large is repaired by a later −1.
- **Negative digits need no borrow.** Two registers hold the quotient so far and the quotient minus one; every new digit is appended to one of the two.
- **Two digits per clock cycle** are produced, since each step is so short.

| State | Work |
|---|---|
| ABS | integers only: absolute value of the divisor, signs |
| PREB, PREA | shift out the leading zeros of divisor and dividend, find special cases |
| ITER | the recurrence: 14 cycles for floating point, 1 to 16 for integers |
| SUM, FIX | turn the carry-save remainder into a normal number and correct the quotient if it is negative |
| POST | integers only: sign of the result |
| DONE | wait for a free slot in MEM/WB, or for M2 of `muladd` if the result is floating point |

The number of iterations follows from the two leading-zero counts, so a small integer quotient finishes early, and a division by zero skips ITER altogether. The leading zeros are counted by `LeadingZeroCounter`, a recursive tree that works for any power-of-two width.

### 8.6 Rounding modes and special values

The arithmetic operations, the fused multiply-adds and the conversions support all five rounding modes, from the instruction's `rm` field or, if it says `DYN`, from the `frm` register:

| `rm` | Mode | Round up when (`g` = guard, `s` = sticky) |
|---|---|---|
| `000` | RNE, nearest, ties to even | `g & (s \| lsb)` |
| `001` | RTZ, toward zero | never |
| `010` | RDN, toward −∞ | `negative & (g \| s)` |
| `011` | RUP, toward +∞ | `positive & (g \| s)` |
| `100` | RMM, nearest, ties away from zero | `g` |

The mode also decides what happens at the edges. An overflow gives ±∞ only if the mode rounds away from zero for that sign, and the largest finite number otherwise. An exact zero sum such as `x + (−x)` is −0 in RDN and +0 in every other mode.

| Case | Result |
|---|---|
| any NaN operand to an arithmetic operation | canonical NaN `0x7FC00000` |
| `∞ − ∞`, `0 × ∞`, `0 / 0`, `∞ / ∞`, `√(x < 0)` | canonical NaN `0x7FC00000`, invalid flag |
| `x / 0` with `x` finite and non-zero | ±∞, divide-by-zero flag |
| `√(±0)`, `√(+∞)` | ±0, +∞ |

Subnormal numbers are handled in hardware as operands and as results, without a trap or a flush to zero.

### 8.7 Exception flags and the CSR file (Zicsr)

`csrfile` sits in EX and holds the control and status register of the F extension:

| Address | CSR | Contents |
|---|---|---|
| `0x001` | `fflags` | `{NV, DZ, OF, UF, NX}`: invalid, divide by zero, overflow, underflow, inexact |
| `0x002` | `frm` | 3-bit dynamic rounding mode |
| `0x003` | `fcsr` | `{frm, fflags}` |

Every unit delivers its five IEEE 754 flags together with the result, and they are ORed into `fflags`, where they stay set until software clears them. A CSR instruction reads the old value through the ALU-result slot, so it is forwarded like any other result.

Two rules keep this state precise. A CSR instruction changes `csrfile` only in the cycle it leaves EX:

```verilog
.commit(!flush_MEM && !cache_miss_MEM)
```

so an instruction on the wrong path never changes it, and one held by a data-cache miss changes it exactly once. And a CSR instruction waits in ID until no older floating-point operation can still deliver flags, so it always sees the flags of every instruction before it.

### 8.8 Cycle-behavior summary

| Event | Penalty |
|---|---|
| `FLW`, `MUL` or an `FPU` operation, followed directly by a use of its result | 1 bubble |
| `FADD`, `FSUB`, `FMUL`, `FCVT.S.W[U]` or a fused multiply-add, followed directly by a use of its result | 3 bubbles, 1 fewer for every instruction in between |
| `FDIV` / `FSQRT`, followed directly by a use of its result | 22 bubbles, 5 for a special case |
| Any of these followed by independent instructions | 0 bubbles |
| A division or square root while another one is running | waits for it |

A long result also waits for a free slot in MEM/WB; only an unbroken run of instructions that all write a register delays it.

---

## 9. Performance analysis

Figures below are expressed in standard pipeline-performance terms. The baseline for comparison is the same pipeline with each feature removed: a stall-on-every-hazard, predict-not-taken, cacheless machine of equal depth.

### 9.1 Ideal pipeline

At steady state the pipeline retires one instruction per cycle:

```
IPC_ideal = 1        CPI_ideal = 1
```

with a per-instruction latency of 6 cycles. Pipelining the datapath into 6 stages shortens the clock period from the single-cycle critical path (fetch, decode, register read, ALU, memory and write-back in series) to approximately the slowest single stage, forwarding plus an ALU operation, so the clock-frequency gain approaches the stage count while CPI stays near 1. Realized throughput is:

```
Throughput = f_clk / CPI     (instructions / second)
```

Every mechanism below therefore serves to keep CPI close to 1 without lengthening the critical path.

### 9.2 The CPI model

Hazards add stall cycles, so achieved CPI is:

```
CPI = 1 + CPI_load_use + CPI_long + CPI_branch + CPI_icache + CPI_dcache
```

with the individual adders:

```
CPI_load_use = f_load_use x 1                  (also MUL and FPU operations)
CPI_long     = sum of f_op x (stalled cycles)   (0 to 3 for FP arithmetic, up to 22 for FDIV)
CPI_icache   = m_I x P_I                       (P_I ~ 1)
CPI_dcache   = f_mem x m_D x P_D               (P_D ~ 1 clean, 2 dirty-evict)
CPI_branch   = (branch/jump penalty, below)
```

where `f_load_use` is the fraction of instructions forming the second half of an unavoidable load-use pair, `f_op` the fraction that wait for a multi-cycle operation, `f_mem` the fraction that are loads or stores, `m_I` and `m_D` the instruction and data miss rates, and `P_I` and `P_D` the respective miss penalties.

### 9.3 Forwarding

Without forwarding, a RAW dependence stalls the consumer until the producer writes back: up to **3 bubbles** for a distance-1 dependence, 2 for distance-2, and 1 for distance-3. Full forwarding reduces all of these to **0**, leaving the **load-use** case that no bypass can cover, at **1** bubble, and the multi-cycle operations. Forwarding therefore removes an `O(3 × dependency_density)` term from CPI and replaces it with the much smaller `f_load_use × 1`.

### 9.4 Branch prediction

Let `p_b` be the fraction of instructions that are conditional branches, `p_t` the fraction of those taken, and `m` the misprediction rate.

**Baseline (predict-not-taken, resolve in MEM).** Every taken branch mispredicts and flushes 4 cycles:

```
CPI_branch_baseline = p_b x p_t x 4
```

This is the largest single CPI adder in the machine, a direct consequence of resolving in MEM with a depth-4 flush.

**With Gshare + BTB.** A correct not-taken prediction costs 0, a correct taken prediction costs 1, and a misprediction costs 4:

```
CPI_branch_gshare ~ p_b x [ 4m + (1 - m) x p_t x 1 ]
```

For a representative branch-heavy workload with `p_b ~ 0.2`, `p_t ~ 0.6`, and a Gshare accuracy near 90% (`m ~ 0.1`):

```
baseline : 0.2 x 0.6 x 4                 = 0.48  CPI
gshare   : 0.2 x [4(0.1) + 0.9(0.6)(1)]  = 0.2 x [0.40 + 0.54] = 0.188 CPI
```

a reduction of roughly **2.5x** in the branch contribution to CPI, obtained by trading a 4-cycle flush for a 1-cycle or 0-cycle outcome on the common path. Unconditional jumps are likewise reduced from a guaranteed 4-cycle flush to a 1-cycle bubble once resident in the BTB, with only the first, cold execution mispredicting. This is an Amdahl-style targeting decision: the predictor is applied to the term that dominates, which the MEM-stage resolution made large in the first place.

### 9.5 Caches: average memory access time

Each cache converts a backing-memory access into a single-cycle hit in the common case. In AMAT terms:

```
AMAT = t_hit + miss_rate x miss_penalty
```

The 32-byte (8-word) block amortizes each miss penalty over up to 8 subsequent accesses to the same block through spatial locality, while loops re-reference resident blocks through temporal locality, so `miss_rate` falls sharply once compulsory misses are absorbed. The write-back, write-allocate data cache additionally minimizes backing-memory write traffic: a run of stores to one line produces exactly one memory write at eviction rather than one write per store, which is the governing metric when `miss_penalty` is large. With the idealized single-cycle backing memory used here `miss_penalty` is 1 to 2 cycles, but the formula and structure carry over unchanged to a realistic multi-cycle memory, with only the constant growing.

### 9.6 Combined effect

The features are complementary: forwarding removes the data-hazard term, the caches remove the memory-access term, and the predictor removes most of the deliberately deep branch term. What remains near the CPI floor is compulsory cache misses, occasional load-use bubbles, dependences on long operations, and the residual misprediction rate, all small under locality with a warmed-up predictor, so realized IPC approaches the ideal of 1.

---

## 10. Verification methodology

Every module is verified in isolation by a **self-checking testbench** built on two elements: a **reference (golden) model** that independently computes the intended behavior, and a **scoreboard** that compares the DUT against that model cycle-by-cycle or vector-by-vector, accumulating pass/fail counts and printing a summary with an explicit `ALL TESTS PASSED` / `SOME TESTS FAILED` verdict. Directed tests cover the corner cases, and a large randomized phase then explores the remaining state space.

### 10.1 Module testbenches

**Combinational blocks** are checked against a golden function over directed and randomized vectors:
- `ALU_tb`: a golden RV32I ALU function.
- `ControlUnit_tb`: instruction-encoder helpers drive every opcode, funct3 and funct7 combination and check the full control word, including every F and Zicsr encoding; illegal encodings are checked to produce safe defaults or the error code.
- `ImmGen_tb`: golden sign-extension per instruction format.
- `ForwardingUnit_tb`, `HazardUnit_tb`: golden combinational hazard logic, randomized, with explicit checks that `x0` never forwards and that hazard priority is respected. `HazardUnit_tb` has a directed check for every interlock of Section 5.4 and then compares 100,000 random pipeline states with a model that walks through the list of pending results.
- `LeadingZeroCounter_tb`: every position of the leading one, with random lower bits.

**Sequential and stateful blocks** use a reference model mirroring the DUT's internal state in lockstep:
- `RegFile_tb`: a golden 32-entry array checking asynchronous read, synchronous write, and the `x0` hardwire.
- `IF_ID_tb`: a reference register that checks the priority of reset, flush, halt, bubble and stall every cycle.
- `ICacheMEM_tb` / `DCacheMEM_tb`: mirror the entire tag, valid, dirty and data array and verify the synchronous read, the **write-first bypass**, absence of aliasing, and reset clearing.
- `ICacheCTRL_tb` / `DCacheCTRL_tb`: mirror the controller **FSM** and the load-extract, store-merge and block semantics, checking the outputs each cycle.
- `InstrMem_tb` / `DMEM_tb`: golden byte arrays with explicit **little-endian** checks (byte `k` must reside at address `a+k`), block-assembly verification, `re=0` hold behavior, and for DMEM a watchdog `$finish` and a restricted VCD policy to bound the run.
- `BranchPredictor_tb`: mirrors all three predictor state elements (10-bit GHR, 1024x2-bit PHT, 32-entry BTB) and checks the prediction outputs (`taken`, `target`, `pht_index`) every cycle. It includes state-independent absolute assertions (an empty BTB never predicts taken; a jump that hits predicts taken with the stored target; an instruction that is neither a jump nor a branch never does; a tag mismatch misses; a trained conditional counter flips to taken) plus an 8000-cycle randomized phase exercising GHR shifting, PHT saturation, and BTB install, eviction and tag aliasing against the reference.
- `FPU_tb`: every floating-point operation on the unit that executes it: 510 directed checks of results and flags, plus 7200 random vectors from a C reference model (`testbench/fp_ref/fpu_ref.c`) that runs on the host's IEEE 754 hardware.
- `MulDiv_tb`: integer multiplication and division against a golden function, covering every division and remainder corner case (`/0`, `INT_MIN / -1`, `INT_MIN % -1`) and all three multiply-high variants.
- `CSRFile_tb`: directed checks, then 50,000 random operations against a behavioral model of `fflags`, `frm` and `fcsr`.

### 10.2 Full-system tests

**Full-system integration** is verified by `TOP_tb`, which runs an assembled test program to completion, dumps the architectural register file and data memory, and checks the read-back registers against a hand-computed golden result for the default program (`MegaTest`). The test programs make memory state observable through registers via a read-back epilogue, and several read-backs are deliberately routed through cache lines evicted beforehand, so a correct value proves the write-back to backing memory occurred rather than being served stale from the cache.

`TOP_F_tb` runs the self-checking programs. Each one ends with a signature in `x31`: `0x600D` means every check passed, and any other value is the number of the first failing check.

| Program | Checks | What it covers |
|---|---|---|
| `F_ISA_test` | 156 | every F instruction with special and random operands, conversions in every rounding mode |
| `F_hazard_test` | 24 | forwarding and interlocks for FP values, `x`/`f` aliasing, wrong-path FP instructions, FP data in dirty evictions |
| `F_flags_test` | 120 | `fflags` after every instruction |
| `F_round_test` | 100 | the five arithmetic operations in every rounding mode, from `rm` and from `frm` |
| `F_fma_test` | 80 | the four fused multiply-adds in every rounding mode, with flags |
| `F_CSR_test` | 14 | all CSR instructions, sticky flags, dynamic rounding, no effect from wrong-path instructions |
| `Stall_test` | 11 | the stall rules of Section 5.3 |
| `Jump_test` | 16 | link addresses, `JALR` from every forwarding path, changing targets, shared BTB entries |
| `MultiCycle_test` | 29 | the interlocks and collisions of Section 5.4, with cold and warm caches |

### 10.3 Beyond the testbenches

- **Random programs against QEMU.** `testbench/qemu/run.sh` generates random RV32IMF programs with loops, calls, conflicting cache lines and bursts of long operations, runs them on the core and on QEMU, and compares all registers, `fcsr` and a hash of the data memory. The last full run was 2000 programs, all matching.
- **Random operations.** 33 million random operations on `muladd`, `divsqrt` and `FPU`, weighted towards ties, cancellation and the exponent limits, matched the reference model.
- **Fault injection.** A test is only useful if it fails when the design is wrong. Of 120 deliberate one-line breakages of the RTL, 118 make at least one check fail. The other two only cost cycles and cannot change a result.
- **Synthesis check.** The full core, with the two backing memories as black boxes, passes the Yosys check without inferred latches or combinational loops, which simulation does not reliably reveal.

---

## 11. Building and running

Simulated with Icarus Verilog:

```sh
# a single module testbench
iverilog -o sim source/ALU.v testbench/ALU_tb.v && vvp sim

# the full core, run from testbench/ because the program path is relative
cd testbench
iverilog -o core TOP_tb.v ../source/*.v && vvp core
```

The processor loads its program from `programs/split_instructions.dat`, stored little-endian with one byte per line. `TOP_tb` prints the final register file, the final PC, a formatted dump of data memory, and a pass/fail verdict for the default program.

The floating-point and pipeline tests also run from `testbench/`:

```sh
# the FPU, muladd and divsqrt against the reference vectors
iverilog -g2012 -o fpu FPU_tb.v ../source/FPU.v ../source/MulAdd.v ../source/DivSqrt.v \
    ../source/LeadingZeroCounter.v && vvp fpu

# integer multiplication and division (several minutes in Icarus)
iverilog -g2012 -o muldiv MulDiv_tb.v ../source/MulAdd.v ../source/DivSqrt.v \
    ../source/LeadingZeroCounter.v && vvp muldiv

# the self-checking programs on the full core
for p in F_ISA_test F_hazard_test F_CSR_test F_flags_test F_round_test F_fma_test Stall_test Jump_test MultiCycle_test; do
    iverilog -g2012 -DPROG="\"../programs/split_$p.dat\"" -o core_p TOP_F_tb.v ../source/*.v && vvp core_p | grep RESULT
done
```

New programs are assembled with `programs/build_program.sh prog.s`, which needs the RISC-V binutils (`binutils-riscv64-unknown-elf` on Ubuntu). The QEMU comparison also needs `verilator` and `qemu-user`; its arguments are the first seed, the last seed and the number of parallel jobs:

```sh
testbench/qemu/run.sh 1 200 4
```

For synthesis with Yosys, replace `DMEM.v` and `InstrMem.v` with black-box stubs. Otherwise each 8 KB memory is turned into registers, which takes gigabytes of memory.

The top level of the original single-cycle processor that this project started from is kept in `legacy/` as history. It is not part of the build and no longer runs on its own.

---

## 12. Known simplifications and future work

- **Backing-memory latency** is single-cycle behavioral, so cache miss penalties reflect FSM transition overhead (1 to 2 cycles) rather than realistic DRAM latency. The cache structure and policies are otherwise complete.
- **Committed (non-speculative) GHR.** Predictions use slightly stale global history. A speculative GHR with per-branch checkpoint and repair would raise accuracy at the cost of repair logic; the threaded-index plumbing already provides most of the required infrastructure.
- **No Return Address Stack.** `JALR`-based returns whose target changes per call are the main residual mispredictors, and a RAS is the obvious next addition.
- **One division at a time.** `divsqrt` is iterative, so back-to-back divisions or square roots wait for each other.
- **No traps or privileged state.** `ecall`, `ebreak`, `fence` and illegal instructions execute as NOPs, and only the floating-point CSRs exist. This is a user-mode RV32IMF core; a custom `0xFFFFFFFF` HALT terminates programs.

---
