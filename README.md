# RV32IM 6-Stage Pipelined Processor with L1 Instruction/Data Caches and a Gshare + BTB Dynamic Branch Predictor

**Author:** Agnibha Sarkar

A synthesizable RTL implementation of a 32-bit RISC-V processor implementing the **RV32I** base integer ISA and the **RV32M** multiply/divide extension. The core is a six-stage in-order pipeline with full operand forwarding, a load-use interlock, split direct-mapped L1 instruction and data caches (the data cache is write-back / write-allocate), and a Gshare + Branch Target Buffer dynamic branch predictor. The design is written in Verilog-2001 (no SystemVerilog constructs, so it elaborates cleanly under Icarus and Yosys) and is verified module-by-module with self-checking testbenches built around reference (golden) models and scoreboards.

The remainder of this document describes the microarchitecture in detail, enumerates the supported instruction set, justifies the two design decisions that most shape the pipeline (splitting IF but not MEM, and resolving branches in MEM), works through the hazard/forwarding network, the cache hierarchy and its address arithmetic, and the branch predictor, then analyzes the whole thing in the standard performance vocabulary (CPI/IPC, throughput, latency, AMAT, misprediction penalty), and finally documents the verification methodology.

---

## 1. Repository layout

```
source/       RTL (one module per file)
programs/     assembled test programs (split_instructions.dat, little-endian byte-per-line)
testbench/    self-checking testbenches (one per module + a top-level integration TB)
```

Top-level module: `top` (`source/TOP.v`). Backing memories are initialized from `programs/split_instructions.dat` via `$readmemh`.

---

## 2. Pipeline overview

The pipeline has **six stages**:

```
IF1  ->  IF2  ->  ID  ->  EX  ->  MEM  ->  WB
```

Instruction fetch is split into two physical stages (**IF1** and **IF2**) to accommodate a *synchronous-read* instruction cache; the reasoning is developed in Section 5. The remaining stages — decode (**ID**), execute (**EX**), memory (**MEM**), and write-back (**WB**) — are the classic RISC pipeline stages. Branch resolution and the data-cache access both live in **MEM**.

The stage boundaries are registered by the pipeline latches `if1_if2`, `if_id`, `id_ex`, `ex_mem`, and `mem_wb`. Under ideal conditions the pipeline sustains a throughput of **one instruction retired per cycle (IPC = 1)**; the per-instruction latency from fetch to write-back is **six cycles**.

### 2.1 Per-stage datapath

**IF1 — `if1_stage`.** Holds the architectural program counter (`ff PC`), a `PC+4` adder, the next-PC selection mux, and the instruction-cache SRAM (`icache_mem`). The next-PC mux is a strict priority network:

```
pc_next = mispredict    ? redirect_pc     // MEM says we went the wrong way (correct-path address)
        : predict_taken ? predict_target  // IF2 predictor says this fetch is a taken branch
        :                 pc + 4;          // sequential
```

The SRAM is *indexed* here using `pc_current[9:5]`, but because the cache read is registered, the *data* only becomes available in the next stage. `halt_pc = en_low | bubble | cache_miss` freezes the PC on a decode-side halt, a load-use bubble, or any cache stall.

**IF2 — `if2_stage`.** Contains the instruction-cache controller FSM (`icache_ctrl`) and the backing instruction memory (`instrmem`). The controller compares the tag delivered by the SRAM against `pc[12:10]`, produces the fetched instruction word (or a NOP on a miss), asserts `cache_miss` to stall on a miss, and drives the refill machinery. The predictor is queried using the IF2 program counter (`pc_IF1IF2`), so the prediction is logically made "in IF2."

**ID — `id_stage`.** Register file (`regfile`), immediate generator (`immgen`), and the main decoder (`controlunit`). The register file has two asynchronous read ports (with a hardwired `x0 = 0`) and one synchronous write port. Because reads are combinational and writes are clocked, a value written by WB in the same cycle it is read in ID is bypassed by the forwarding network (Section 6, hazard 3). The decoder emits every control signal for the downstream stages; on a `bubble` it emits an all-zero (NOP) control word.

**EX — `ex_stage`.** The ALU, the two operand-select muxes (register/PC for the A input, register/immediate for the B input), the operand-forwarding muxes, and the `PC + immediate` adder. The forwarded `rs2` value produced here is what a store later writes to memory, and the address for a load/store (`base + offset`) is computed here — a timing fact that matters for the data cache (Section 5.2).

**MEM — `mem_stage`.** The L1 data cache (`dcache_mem` + `dcache_ctrl`) and its backing DRAM (`dmem`), plus **branch resolution and the branch-predictor update**. This is where the actual branch direction (`ALUResult[0]`) is known, where a misprediction is detected, and where the correct redirect PC, the PHT/GHR update, and the BTB install are generated.

**WB — `wb_stage`.** A 4-to-1 write-back mux selecting among the loaded data, the ALU result, the immediate, and `PC+4`, feeding the register-file write port.

### 2.2 Control encodings

Two 2-bit selectors steer the datapath and are produced by `controlunit`:

| `pcSEL` | next-PC source | used by |
|---|---|---|
| `00` | `PC + 4` | sequential |
| `01` | `ALUResult` | JALR (target = `rs1 + imm`, LSB cleared) |
| `10` | `PC + Imm` | JAL |
| `11` | branch (taken → `PC + Imm`, else `PC + 4`) | conditional branches |

| `regSEL` | write-back source |
|---|---|
| `00` | data-memory load result |
| `01` | ALU result |
| `10` | immediate (LUI) |
| `11` | `PC + 4` (JAL/JALR link) |

The ALU control field is 5 bits (widened from 4 to admit the eight M-extension operations). The branch comparators (`equal`, `not_equal`, `SLT`, `SLTU`, `greater_equal`, `greater_equal_sign`) return their boolean result in bit 0 of the ALU output, so **`ALUResult[0]` is the "branch taken" signal** consumed in MEM.

### 2.3 What each pipeline register carries

Beyond the usual datapath/control fields, two predictor fields are threaded from fetch all the way to MEM so that the branch predictor can be updated correctly (Section 7):

- `pred_next_pc[31:0]` — the next-PC that fetch actually committed to for this instruction (predicted target if predicted-taken, else `PC+4`).
- `pht_index[9:0]` — the exact Pattern History Table index that was used to predict this instruction.

Both ride through `if_id → id_ex → ex_mem` into `mem_stage`.

---

## 3. Supported instruction set (RV32I + RV32M)

Every instruction below is decoded by `controlunit` and executed by the datapath. `ecall`/`ebreak` are intentionally **not** implemented. A non-standard all-ones word (`0xFFFFFFFF`) is decoded as a custom **HALT** that freezes the PC (used to terminate test programs).

### 3.1 Integer computation — register/immediate (opcode `0010011`)

| Instr | funct3 | funct7/imm | Operation |
|---|---|---|---|
| `ADDI`  | `000` | — | `rd = rs1 + sext(imm)` |
| `SLTI`  | `010` | — | `rd = (rs1 <s imm)` |
| `SLTIU` | `011` | — | `rd = (rs1 <u imm)` |
| `XORI`  | `100` | — | `rd = rs1 ^ imm` |
| `ORI`   | `110` | — | `rd = rs1 | imm` |
| `ANDI`  | `111` | — | `rd = rs1 & imm` |
| `SLLI`  | `001` | `0000000` | `rd = rs1 << shamt` |
| `SRLI`  | `101` | `0000000` | `rd = rs1 >>u shamt` |
| `SRAI`  | `101` | `0100000` | `rd = rs1 >>s shamt` |

### 3.2 Integer computation — register/register (opcode `0110011`, funct7 `0000000`/`0100000`)

| Instr | funct3 | funct7 | Operation |
|---|---|---|---|
| `ADD`  | `000` | `0000000` | `rd = rs1 + rs2` |
| `SUB`  | `000` | `0100000` | `rd = rs1 - rs2` |
| `SLL`  | `001` | `0000000` | `rd = rs1 << rs2[4:0]` |
| `SLT`  | `010` | `0000000` | `rd = (rs1 <s rs2)` |
| `SLTU` | `011` | `0000000` | `rd = (rs1 <u rs2)` |
| `XOR`  | `100` | `0000000` | `rd = rs1 ^ rs2` |
| `SRL`  | `101` | `0000000` | `rd = rs1 >>u rs2[4:0]` |
| `SRA`  | `101` | `0100000` | `rd = rs1 >>s rs2[4:0]` |
| `OR`   | `110` | `0000000` | `rd = rs1 | rs2` |
| `AND`  | `111` | `0000000` | `rd = rs1 & rs2` |

### 3.3 M extension (opcode `0110011`, funct7 `0000001`)

| Instr | funct3 | Operation |
|---|---|---|
| `MUL`    | `000` | `rd = (rs1 * rs2)[31:0]` |
| `MULH`   | `001` | `rd = (rs1 *s rs2)[63:32]` |
| `MULHSU` | `010` | `rd = (rs1_s * rs2_u)[63:32]` |
| `MULHU`  | `011` | `rd = (rs1 *u rs2)[63:32]` |
| `DIV`    | `100` | signed division (`/0 → -1`, `INT_MIN/-1 → INT_MIN`) |
| `DIVU`   | `101` | unsigned division (`/0 → 0xFFFFFFFF`) |
| `REM`    | `110` | signed remainder (`/0 → rs1`, `INT_MIN%-1 → 0`) |
| `REMU`   | `111` | unsigned remainder (`/0 → rs1`) |

The division/remainder corner cases follow the RISC-V specification exactly, and the ALU testbench checks each one explicitly.

### 3.4 Control transfer

| Instr | opcode | funct3 | Target |
|---|---|---|---|
| `JAL`  | `1101111` | — | `PC + Jimm`, link `PC+4` |
| `JALR` | `1100111` | `000` | `(rs1 + Iimm) & ~1`, link `PC+4` |
| `BEQ`  | `1100011` | `000` | taken if `rs1 == rs2` |
| `BNE`  | `1100011` | `001` | taken if `rs1 != rs2` |
| `BLT`  | `1100011` | `100` | taken if `rs1 <s rs2` |
| `BGE`  | `1100011` | `101` | taken if `rs1 >=s rs2` |
| `BLTU` | `1100011` | `110` | taken if `rs1 <u rs2` |
| `BGEU` | `1100011` | `111` | taken if `rs1 >=u rs2` |

### 3.5 Loads / stores

| Instr | opcode | funct3 | Access |
|---|---|---|---|
| `LB`  | `0000011` | `000` | byte, sign-extended |
| `LH`  | `0000011` | `001` | half, sign-extended |
| `LW`  | `0000011` | `010` | word |
| `LBU` | `0000011` | `100` | byte, zero-extended |
| `LHU` | `0000011` | `101` | half, zero-extended |
| `SB`  | `0100011` | `000` | byte |
| `SH`  | `0100011` | `001` | half |
| `SW`  | `0100011` | `010` | word |

Sub-word extraction (loads) and read-modify-write merging (stores) are performed inside the data-cache controller (Section 6 of the cache discussion), operating on the cached 256-bit block.

### 3.6 Upper-immediate

| Instr | opcode | Operation |
|---|---|---|
| `LUI`   | `0110111` | `rd = imm << 12` |
| `AUIPC` | `0010111` | `rd = PC + (imm << 12)` |

---

## 4. Instruction encoding and immediate generation

`immgen` reconstructs the sign-extended immediate for every instruction format from the raw instruction word using an opcode `casex`:

- **I-type** (`ADDI…`, loads, `JALR`): `{{21{i[31]}}, i[30:20]}`
- **S-type** (stores): `{{21{i[31]}}, i[30:25], i[11:7]}`
- **B-type** (branches): `{{20{i[31]}}, i[7], i[30:25], i[11:8], 1'b0}` (implicit LSB 0)
- **U-type** (`LUI`, `AUIPC`): `{i[31:12], 12'b0}`
- **J-type** (`JAL`): `{{12{i[31]}}, i[19:12], i[20], i[30:25], i[24:21], 1'b0}`

The immediate generator is purely combinational and is checked independently against a golden sign-extension model over both directed corner cases and 500 randomized vectors.

---

## 5. Why the fetch stage is split into two, but the memory stage is not

This asymmetry is the single most important structural decision in the pipeline, and it follows directly from *where the address for a cache access is produced relative to the stage that needs the data*.

### 5.1 The instruction cache forces IF into two stages

The instruction cache SRAM (`icache_mem`) is a **synchronous-read** memory: the index is presented on one clock edge and the line comes out registered on the next. This is deliberate — synchronous-read SRAM/block-RAM is what real caches (and FPGA BRAMs) actually are, and it keeps the read out of the combinational critical path.

But the address the instruction cache needs *is the program counter*, and the PC is produced in the very same front-end stage that consumes the fetched instruction. With a single-cycle IF stage you would have to either (a) make the cache combinational-read (defeating the point and lengthening the critical path), or (b) accept that the instruction arrives a cycle late and stall every fetch. Splitting fetch resolves this cleanly:

- **IF1** presents `pc_current[9:5]` to the SRAM (launches the read) and computes `PC+4`.
- **IF2** receives the registered line one cycle later, does tag comparison / hit detection in `icache_ctrl`, and delivers the instruction word.

The result is a fully pipelined front end that sustains one fetch per cycle out of a synchronous-read cache, at the cost of one extra cycle of *fetch latency* (which only shows up as a one-slot-deeper misprediction pipe, not as reduced throughput).

### 5.2 The memory stage does not need splitting

The data cache SRAM (`dcache_mem`) is *also* synchronous-read, so by the same logic it would seem to need two stages too. It does not — because **the address for a load/store is produced one stage early, in EX**, not in MEM. The effective address `base + offset` is computed by the EX-stage ALU. The data cache is then indexed with the *un-staged* EX ALU result that crosses the EX/MEM boundary:

```verilog
dcache_mem DCACHE(
    ...
    .rd_index(ALUREsult_direct[9:5]),   // driven by ALUResult_EX (EX stage), not the staged copy
    ...
);
```

So the synchronous cache read is launched from EX and the line lands in MEM exactly when the controller needs it. EX plays the same role for the data cache that IF1 plays for the instruction cache — it is the "address a cycle early" stage. Because that extra cycle is already provided for free by the existing EX→MEM boundary, no additional MEM sub-stage is required. Splitting MEM would only add pipeline depth (a deeper store/branch penalty) for no benefit.

The controller itself (`dcache_ctrl`) uses the *staged* address (`ALUResult_in`, from EX/MEM) for tag comparison and hit/miss logic, so the probe (index, from EX) and the resolution (tag, from EX/MEM) are correctly aligned across the boundary.

### 5.3 Branch resolution in MEM (and its consequence)

Branches are resolved in **MEM**, not EX. The comparator result `ALUResult[0]` is available at the end of EX, but the redirect is taken in MEM (`mem_stage` computes `redirect_pc` and `mispredict`). This keeps branch operands on the same forwarding paths as ordinary ALU operands and unifies every PC-redirect at a single point.

The cost is a **deeper misprediction penalty**: when a branch is in MEM, the four younger instructions occupying EX, ID, IF2 and IF1 are on the wrong path and must be flushed — a **4-cycle** bubble on every misprediction. This is precisely why a dynamic branch predictor pays off so heavily here (Section 8): the term it attacks is the largest CPI adder in the machine.

---

## 6. Hazards, forwarding, and interlocks

The pipeline resolves all read-after-write (RAW) data hazards by forwarding, and covers the one hazard that forwarding cannot (load-use) with a single-cycle interlock. `forwardunit` is purely combinational; `hazardunit` produces only the load-use bubble (branch flushes are generated in MEM, see Section 8).

### 6.1 The four forwarded hazards

The forwarding unit implements four distinct bypass paths. In each snippet below, the dependency is on the register named, and the arrow indicates the pipeline register the value is forwarded *from*.

**Hazard 1 — EX/MEM → EX (distance-1 RAW into an ALU operand).**
The producer is one instruction ahead and is sitting in EX/MEM; its result is forwarded into the ALU input of the consumer in EX. Encoded as `EXMEM` (`2'b01`).

```asm
add  x1, x2, x3      # x1 produced, now in EX/MEM
sub  x4, x1, x5      # needs x1 in EX  ->  forward from EX/MEM
```

**Hazard 2 — MEM/WB → EX (distance-2 RAW into an ALU operand).**
The producer is two instructions ahead and has reached MEM/WB; its result is forwarded into EX. Encoded as `MEMWB` (`2'b10`). Hazard 1 takes priority over hazard 2 when both match (the nearer, newer value wins).

```asm
add  x1, x2, x3      # x1 produced
or   x6, x7, x8      # unrelated filler
sub  x4, x1, x5      # x1 now in MEM/WB  ->  forward from MEM/WB
```

**Hazard 3 — MEM/WB → ID (the write-back / decode bypass).**
The register file writes synchronously and reads asynchronously, so an instruction in ID that reads a register being written by WB *in the same cycle* would otherwise read the stale value. The forwarding unit detects `MEM/WB.rd == IF/ID.rs1/rs2` and substitutes the write-back datum directly in ID.

```asm
add  x1, x2, x3      # I1
addi x6, x0, 1       # I2
addi x7, x0, 2       # I3
and  x4, x1, x5      # I4 is in ID the cycle I1 is in WB  ->  bypass into ID
```

**Hazard 4 — MEM/WB → MEM (store-data forwarding).**
A store writes the value in its `rs2`. When that datum is produced by a nearby instruction that only becomes available as the store reaches MEM (the canonical case being a load feeding a store), the value is injected into the store's write-data path in the MEM stage via `mem_rs2_fwrd`, which matches `MEM/WB.rd == EX/MEM.rs2`.

```asm
lw   x1, 0(x5)       # load into x1
sw   x1, 0(x6)       # store x1: loaded value forwarded MEM/WB -> MEM store path
```

### 6.2 The load-use interlock (stall + bubble)

Forwarding cannot cover a load feeding an immediately dependent instruction, because a load's data is only available after MEM — too late to forward into the dependent instruction's EX. `hazardunit` detects this:

```verilog
bubble = id_ex_memRE && (id_ex_rd != 0) &&
         (id_ex_rd == if_id_rs1 || id_ex_rd == if_id_rs2);
```

When asserted, `bubble` (a) freezes the PC and the IF1/IF2 and IF/ID registers (a **stall**), and (b) forces the control unit to emit a NOP into ID/EX (a **bubble**), delaying the dependent instruction by exactly one cycle. After that single cycle the load has reached MEM/WB and the value is supplied by ordinary forwarding.

```asm
lw   x1, 0(x2)       # load
add  x3, x1, x4      # dependent -> 1-cycle load-use bubble, then forwarded
```

This is the only RAW situation that costs a cycle; all others are fully bypassed.

---

## 7. Memory hierarchy: direct-mapped L1 caches

Both L1 caches are **1 KB, direct-mapped, with 32-byte (8-word) blocks**, giving **32 lines**. They sit in front of 8 KB behavioral backing memories. The instruction cache is read-only; the data cache is **write-back with write-allocate**.

### 7.1 Geometry and address decomposition

With a 1 KB cache and 32-byte blocks:

```
lines = cache_size / block_size = 1024 / 32 = 32          -> 5 index bits
block = 32 B = 8 words x 4 B     -> 3 word-offset bits + 2 byte-offset bits
backing memory = 8 KB            -> 13 address bits [12:0]
tag = remaining high bits        -> [12:10]  (3 bits)
```

An address is therefore split as:

```
 12      10 9        5 4    2 1   0
+----------+----------+------+-----+
|  tag(3)  | index(5) | word | byte|
+----------+----------+------+-----+
```

Because the backing memory (8 KB) is eight times the cache (1 KB), each of the 32 lines can hold any of `8 KB / 1 KB = 8` distinct blocks — i.e., 8 possible tag values per index. Two addresses collide (map to the same line) exactly when they share `addr[9:5]` but differ in `addr[12:10]`; that property is what the data-cache test programs exploit to force conflict misses and dirty evictions.

Cache line formats:

- **I-cache line = 260 bits:** `{ valid(1), tag(3), data(256) }`. Storage = `32 × 260` bits; the 256-bit data field per line × 32 lines is exactly 1 KB of instructions.
- **D-cache line = 261 bits:** `{ valid(1), dirty(1), tag(3), data(256) }`. The extra **dirty** bit is what makes the write-back policy possible.

Both SRAMs (`icache_mem`, `dcache_mem`) are synchronous-read with a **write-first bypass**: if the same index is written and read on one edge, the read returns the just-written line. This guarantees a refill is visible to the very next access without an extra cycle.

### 7.2 Instruction-cache controller

`icache_ctrl` is a three-state FSM: **NORUN → IDLE → REFILL**.

- **NORUN** exists solely to guarantee the *first* post-reset state is IDLE, never REFILL — a cold-start guard that prevents the controller from acting on the garbage line that the synchronous SRAM emits on the first cycle.
- **IDLE**: on a **hit** (`valid && tag == pc[12:10]`), the requested word is selected from the 8-word line (`block[pc[4:2]*32 +: 32]`) and delivered with no stall. On a **miss**, a NOP is injected into ID, `cache_miss` is asserted (stalling the front end), and the backing instruction memory read is launched at the block-aligned address.
- **REFILL**: the block returned by the backing memory is written into the cache line (`{valid, tag, block}`), and the requested word is simultaneously forwarded to ID so the missing instruction is not delayed an extra cycle.

**Instruction-cache miss penalty ≈ 1 stall cycle** (the IDLE-miss cycle), after which the block is resident and subsequent accesses to it hit.

### 7.3 Data-cache controller — write-back / write-allocate

`dcache_ctrl` is a four-state FSM: **NORUN → IDLE → {EVICT, REFILL}**, implementing write-back with write-allocate.

Policy rationale:

- **Write-allocate**: a store that misses first brings the block into the cache (refill), then merges the store into it. This pays off under spatial/temporal locality: subsequent stores/loads to the same block hit.
- **Write-back**: a modified (dirty) line is written to the backing memory *only when it is evicted*, not on every store. This collapses a burst of stores to one line into a single memory write at eviction time, drastically reducing backing-memory write traffic relative to write-through.

Miss handling:

- **Read/write hit**: served in one cycle. A write hit sets the **dirty** bit and merges the new data into the cached block.
- **Clean miss** (line invalid, or valid+clean with a different tag): go straight to **REFILL** (allocate the block, and for a store, merge). **≈ 1 stall cycle.**
- **Dirty miss** (the resident line is valid *and* dirty and must be displaced): go to **EVICT** first — write the dirty victim block back to memory at its own block-aligned address (`{tag_cache, index}`) — then **REFILL** the requested block. **≈ 2 stall cycles.**

Store data that arrives during a stall is captured in `st_fwrd_data_latch` so it survives the multi-cycle miss and is correctly merged during REFILL.

**Sub-word access** is handled entirely inside the controller. Loads use a `load_data` function that extracts the addressed byte/half/word from the 256-bit block and applies sign- or zero-extension per `dmemMode` (`LB/LH/LW/LBU/LHU`). Stores use a `write_block` read-modify-write function that splices the new byte/half/word into the correct lane of the cached block (`SB/SH/SW`) and re-marks the line dirty. The backing DRAM only ever sees full 256-bit block transfers; all narrow-access logic lives in the cache.

### 7.4 A note on backing-memory latency

The backing memories (`instrmem`, `dmem`) are modeled as single-cycle behavioral arrays, so the miss penalties above (1–2 cycles) reflect only the controller's FSM transition overhead, not a realistic DRAM latency of tens to hundreds of cycles. The cache *structure* — tags, valid/dirty bits, block granularity, write-back/allocate, eviction — is fully realistic; only the DRAM timing is idealized. The AMAT analysis in Section 9 is written so that a realistic penalty can be substituted directly.

---

## 8. Dynamic branch prediction: Gshare + BTB

Because branches resolve in MEM, a misprediction costs a 4-cycle flush. To recover most of that, the core predicts branch direction *and* target in the fetch stage and only flushes when the prediction is wrong.

Two structures cooperate (`branch_predictor` wraps both):

- **Gshare** (`gshare`) predicts **direction** (taken/not-taken) for conditional branches.
- **BTB** (`btb`) predicts the **target** and identifies whether a fetched PC is a known control-transfer instruction at all.

### 8.1 Gshare specification

- **GHR** (Global History Register): **10 bits**, recording the outcomes of the last 10 conditional branches.
- **PHT** (Pattern History Table): **2^10 = 1024** entries of **2-bit saturating counters** (2048 bits total). Counters are initialized to `2'b01` — *weakly not-taken* — so a cold branch predicts not-taken (matching the fall-through default).
- **Index**: `pht_index = GHR ^ pc[11:2]`. XOR-ing the global history with the PC bits ("gshare") de-aliases correlated branches that would otherwise thrash a single PC-indexed counter. `pc[11:2]` is used because instructions are 4-byte aligned (the low two bits are always zero).
- **Prediction**: `pht_taken = PHT[pht_index][1]` — the counter MSB.

### 8.2 BTB specification

- **32 entries**, direct-mapped, **tagged** (it behaves like a small cache).
- **Entry** = `{ valid, is_cond, tag(25), target(32) }`.
- **Index** = `pc[6:2]`, **tag** = `pc[31:7]`. The tag check is what makes the target trustworthy: a hit means *this exact PC* is a known branch/jump, so its stored target is valid (no aliasing).
- `is_cond` distinguishes a conditional branch (direction comes from the PHT) from an unconditional jump (always taken).

### 8.3 Where prediction happens, and the redirect

The predictor is instantiated at the top level but is driven by the **IF2** program counter (`pc_IF1IF2`), so it is logically an IF2-stage predictor. The prediction is:

```verilog
taken        = enable_bp && btb_hit && (!btb_is_cond || pht_taken);
target_out   = btb_target;
pred_next_pc = taken ? btb_target : PC_4;
```

`enable_bp = !cache_miss && !bubble_HU` — the predictor is silenced during any stall, so it never redirects a frozen front end. A prediction can only be *taken* on a BTB hit (you need a target to redirect to); an unconditional jump is taken whenever its BTB entry hits, while a conditional branch additionally requires the PHT to say taken.

Because the prediction is made in IF2, the instruction that IF1 sequentially fetched *behind* the branch is on the wrong path. It is squashed by `predict_squash` (which flushes the IF1/IF2 register), and the instruction-cache SRAM injects a NOP on the `predict_taken` cycle so no stale word leaks into decode. This gives a **1-cycle bubble on a correctly predicted taken branch** — versus the 4-cycle flush that a taken branch would otherwise incur.

The IF1 next-PC priority (`mispredict > predict_taken > PC+4`) guarantees that a correct-path redirect from MEM always overrides a speculative prediction from IF2 in the same cycle.

### 8.4 Resolution and update (in MEM)

When the control instruction reaches MEM, the actual outcome is known:

```verilog
is_ctrl      = (pcSEL==11) || (pcSEL==10) || (pcSEL==01);      // branch, JAL, JALR
branch_taken = (pcSEL==11) ? ALUResult[0] : (is_ctrl ? 1 : 0); // jumps always taken
redirect_pc  = (pcSEL==01) ? ALUResult            // JALR: rs1+imm
             : (pcSEL==10) ? PC_Imm               // JAL:  pc+imm
             : (pcSEL==11 && ALUResult[0]) ? PC_Imm// taken branch
             :               PC_4;                 // not-taken / fall-through
mispredict   = is_ctrl && (redirect_pc != pred_next_pc);       // fetched wrong next-PC?
```

A **misprediction** is simply the fetched next-PC (`pred_next_pc`, threaded down from IF2) disagreeing with the resolved next-PC. This one comparison uniformly catches wrong-direction, wrong-target (e.g. a stale JALR target), and cold (not-yet-in-BTB) branches. On a misprediction, `flush_MEM` squashes IF1/IF2, IF/ID, ID/EX and EX/MEM, and the PC is redirected to `redirect_pc`.

**The two structures update on different conditions — this is deliberate:**

- **PHT + GHR update only for conditional branches** (`update_en && update_is_cond`). The 2-bit counter at the *threaded* `pht_index` is saturating-incremented/decremented by the actual outcome, and the actual outcome is shifted into the GHR. Jumps carry no directional information and are excluded from the history.
- **BTB installs on any *taken* control transfer** (`update_btb = is_ctrl && branch_taken`) — taken branches, JALs and JALRs all deposit their `{tag, target, is_cond}`. A never-taken branch never pollutes the BTB.

### 8.5 Committed history and why the index is threaded

The GHR is **committed**, not speculative: it is updated only when a branch *resolves* in MEM, in program order. This avoids any need for GHR checkpoint/repair on a misprediction — flushed (younger) instructions never reached MEM, so they never perturbed the history. The trade-off is slightly staler history at predict time, in exchange for a much simpler and provably correct update path.

There is one subtlety this creates. Between the moment a branch is predicted (in IF2) and the moment it commits (in MEM), the GHR can advance because *older* branches commit in the interim. If the update recomputed the index from the current GHR, it would touch the wrong counter. This is why `pht_index` is **captured at predict time and threaded down the pipe** — the update writes back to exactly the counter that produced the prediction, regardless of how the GHR has moved. This threading is what makes committed-history Gshare correct in a pipeline with a multi-cycle predict-to-commit distance.

### 8.6 Cycle behavior summary

| Event | Penalty |
|---|---|
| Correct not-taken prediction | 0 bubbles |
| Correct taken prediction (BTB hit + PHT taken, correct) | 1 bubble |
| Any misprediction (wrong direction, wrong/stale target, or cold branch) | 4-cycle flush |

Cold branches and returns (JALR whose target changes, e.g. call/return) are the main residual mispredictors; a Return Address Stack would be the natural next structure to add.

---

## 9. Performance analysis

All figures are expressed in the standard pipeline-performance vocabulary. The baseline for comparison is the *same* pipeline with each feature removed (a stall-on-every-hazard, predict-not-taken, no-cache machine of equal depth).

### 9.1 Ideal pipeline

At steady state the pipeline retires one instruction per cycle:

```
IPC_ideal = 1        CPI_ideal = 1
```

with a per-instruction latency of 6 cycles. Pipelining the datapath into 6 stages shortens the clock period from the single-cycle critical path (fetch → decode → register read → ALU → memory → write-back, in series) to roughly the slowest single stage (an ALU op or a cache access), so the clock-frequency speedup approaches the stage count while `CPI` stays near 1. The realized throughput is:

```
Throughput = f_clk / CPI     (instructions / second)
```

so every mechanism below is ultimately a fight to keep `CPI` close to 1 without lengthening the critical path.

### 9.2 The CPI model

Hazards add stall cycles, so the achieved CPI is:

```
CPI = 1 + CPI_load_use + CPI_branch + CPI_icache + CPI_dcache
```

with the individual adders:

```
CPI_load_use = f_load_use x 1
CPI_icache   = m_I x P_I                       (P_I ≈ 1)
CPI_dcache   = f_mem x m_D x P_D               (P_D ≈ 1 clean, 2 dirty-evict)
CPI_branch   = (branch/jump penalty, below)
```

where `f_load_use` is the fraction of instructions that are the second half of an unavoidable load-use pair, `f_mem` the fraction that are loads/stores, `m_I`/`m_D` the instruction/data miss rates, and `P_I`/`P_D` the respective miss penalties.

### 9.3 Forwarding: eliminating the RAW stall term

Without forwarding, a RAW dependence would stall the consumer until the producer wrote back — up to **3 bubbles** for a distance-1 dependence (wait for WB), 2 for distance-2, 1 for distance-3. Full forwarding drives all of these to **0**, leaving only the single **load-use** case that no bypass can cover, at **1** bubble. In other words, forwarding removes an `O(3 × dependency_density)` term from CPI and replaces it with the much smaller `f_load_use × 1`.

### 9.4 Branch prediction: attacking the dominant term

Let `p_b` = fraction of instructions that are conditional branches, `p_t` = fraction of those taken, and `m` = misprediction rate.

**Baseline (predict-not-taken, resolve in MEM).** Every taken branch is a misprediction and flushes 4:

```
CPI_branch_baseline = p_b x p_t x 4
```

This is the largest single CPI adder in the machine, precisely because resolution is in MEM (depth-4 flush).

**With Gshare + BTB.** Correct not-taken costs 0, correct taken costs 1, mispredictions cost 4:

```
CPI_branch_gshare ≈ p_b x [ 4m + (1 - m) x p_t x 1 ]
```

For a representative branch-heavy workload with `p_b ≈ 0.2`, `p_t ≈ 0.6`, and a Gshare accuracy of `~90%` (`m ≈ 0.1`):

```
baseline : 0.2 x 0.6 x 4                 = 0.48  CPI
gshare   : 0.2 x [4(0.1) + 0.9(0.6)(1)]  = 0.2 x [0.40 + 0.54] = 0.188 CPI
```

a reduction of roughly **2.5×** in the branch contribution to CPI — the direct payoff of trading a 4-cycle flush for a 1-cycle (correct-taken) or 0-cycle (correct-not-taken) outcome on the common path. Unconditional jumps are likewise pulled from a guaranteed 4-cycle flush down to a 1-cycle bubble once resident in the BTB (only their first, cold execution mispredicts). This is an Amdahl-style targeting decision: the predictor is spent on the term that dominates, which the MEM-stage resolution made large in the first place.

### 9.5 Caches: average memory access time

Each cache turns a backing-memory access into a single-cycle hit in the common case. In AMAT terms:

```
AMAT = t_hit + miss_rate x miss_penalty
```

The 32-byte (8-word) block size amortizes each miss penalty over up to 8 subsequent accesses to the same block (spatial locality), while loops re-reference resident blocks (temporal locality), so `miss_rate` falls sharply after the compulsory (cold) misses. The write-back/write-allocate data cache additionally minimizes backing-memory *write* traffic: a run of stores to one line produces exactly one memory write (at eviction) instead of one per store, which is the relevant metric when `miss_penalty` is large. With the idealized single-cycle backing memory here `miss_penalty` is 1–2, but the formula and structure carry over unchanged to a realistic multi-cycle memory — only the constant grows.

### 9.6 Putting it together

The features are complementary: forwarding removes the data-hazard term, the caches remove the memory-access term, and the predictor removes most of the (deliberately deep) branch term. What remains near the CPI floor is compulsory cache misses, the occasional load-use bubble, and the residual misprediction rate — all small under locality and a warmed-up predictor, so realized IPC approaches the ideal of 1.

---

## 10. Verification methodology

Every module is verified in isolation by a **self-checking testbench** built on the same two ideas: a **reference (golden) model** that independently computes the intended behavior, and a **scoreboard** that compares the DUT against that model cycle-by-cycle (or vector-by-vector), accumulating pass/fail counts and printing a final summary with an explicit `ALL TESTS PASSED` / `SOME TESTS FAILED` verdict. Directed tests cover the corner cases; a large randomized phase then hammers the state space.

**Combinational blocks** are checked against a golden function over directed + thousands of random vectors:
- `ALU_tb` — a golden RV32IM ALU function, including every division/remainder corner case (`/0`, `INT_MIN / -1`, `INT_MIN % -1`) and all three multiply-high variants.
- `ControlUnit_tb` — instruction-encoder helpers drive every opcode/funct3/funct7 combination and check the full control word; illegal encodings are checked to produce safe defaults / the error code.
- `ImmGen_tb` — golden sign-extension per format.
- `ForwardingUnit_tb`, `HazardUnit_tb` — golden combinational hazard logic, random-fuzzed, with explicit `x0`-never-forwards and priority tests.

**Sequential / stateful blocks** use a reference model that mirrors the DUT's internal state in lockstep:
- `RegFile_tb` — a golden 32-entry array, checking asynchronous read, synchronous write, and the `x0` hardwire.
- `ICacheMEM_tb` / `DCacheMEM_tb` — mirror the entire tag/valid/(dirty)/data array and verify the synchronous read, the **write-first bypass**, absence of aliasing, and reset clearing.
- `ICacheCTRL_tb` / `DCacheCTRL_tb` — mirror the controller **FSM** and the load-extract / store-merge / block semantics, and check every output each cycle. Because the reference defaults every output every cycle, these testbenches specifically catch **missing-default latch** bugs (the class of bug where an output is not assigned on some FSM path and infers a latch) — the affected cycle reports an enable mismatch.
- `InstrMem_tb` / `DMEM_tb` — golden byte arrays with explicit **little-endian** checks (byte `k` must live at address `a+k`), block-assembly verification, `re=0` hold, and (for DMEM) a watchdog `$finish` and a lean VCD policy to keep the run bounded.
- `BranchPredictor_tb` — mirrors **all three** predictor state elements (10-bit GHR, 1024×2-bit PHT, 32-entry BTB) and checks the four prediction outputs (`taken`, `target`, `pred_next_pc`, `pht_index`) every cycle. It includes state-independent **absolute assertions** (empty BTB never predicts taken; an unconditional hit predicts taken with the stored target; a tag mismatch misses; a trained conditional counter flips to taken) plus an 8000-cycle randomized phase that exercises GHR shifting, PHT saturation, and BTB install/evict/tag-aliasing against the reference.

**Full-system integration** is verified by `TOP_tb`, which runs an assembled test program to completion and dumps the architectural register file and data memory. Correctness is established by comparing the final register/memory state against a hand-computed **golden** result for that program. The test programs are written to make memory state observable through registers (a read-back epilogue), and several read-backs are deliberately routed through cache lines that have been evicted first, so a correct value *proves* the write-back to backing memory actually occurred rather than being served stale from the cache.

Two operational lessons are baked into the testbench style: `$dumpvars(0, tb)` is avoided because it recursively dumps the multi-kilobyte memory/PHT/BTB arrays and produces an unusable multi-gigabyte VCD; and per-cycle `PASS` prints are suppressed in the random phases (only failures and a summary are printed) so terminal I/O does not dominate the run.

---

## 11. Building and running

Simulated with Icarus Verilog. From the directory containing the sources:

```sh
# a single module testbench
iverilog -o sim source/ALU.v testbench/ALU_tb.v && vvp sim

# the full core
iverilog -o core source/*.v testbench/TOP_tb.v && vvp core
```

The processor loads its program from `programs/split_instructions.dat` (little-endian, one byte per line). `TOP_tb` prints the final register file, the final PC, and a formatted dump of data memory.

---

## 12. Known simplifications and future work

- **Backing-memory latency** is single-cycle behavioral; cache *miss penalties* are therefore the FSM transition overhead (1–2 cycles), not a realistic DRAM latency. The cache structure and policies are otherwise complete.
- **Committed (non-speculative) GHR.** Predictions use slightly stale global history; a speculative GHR with per-branch checkpoint/repair would raise accuracy at the cost of repair logic (the threaded-index plumbing already carries most of what that would need).
- **No Return Address Stack.** JALR-based returns whose target changes per call are the main residual mispredictors; a RAS is the obvious next addition.
- **`ecall`/`ebreak` and privileged/CSR state are not implemented** — this is a user-mode RV32IM datapath. A custom `0xFFFFFFFF` HALT terminates programs.

---

*RV32IM 6-stage pipeline — instruction & data caches, full forwarding with load-use interlock, and a committed-history Gshare + BTB predictor. Verified module-by-module against golden reference models and end-to-end by architectural-state comparison.*
