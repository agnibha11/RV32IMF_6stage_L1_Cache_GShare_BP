# RV32IM 6-Stage Pipelined Processor with L1 Instruction/Data Caches and a Gshare + BTB Dynamic Branch Predictor

**Author:** Agnibha Sarkar

A synthesizable RTL implementation of a 32-bit RISC-V processor implementing the **RV32I** base integer ISA and the **RV32M** multiply/divide extension. The core is a six-stage in-order pipeline with full operand forwarding, a load-use interlock, split direct-mapped L1 instruction and data caches (the data cache is write-back / write-allocate), and a Gshare + Branch Target Buffer dynamic branch predictor. The design is written in Verilog-2001 (no SystemVerilog constructs, so it elaborates cleanly under Icarus and Yosys) and is verified module-by-module with self-checking testbenches built around reference (golden) models and scoreboards.

The remainder of this document describes the microarchitecture in detail, enumerates the supported instruction set, justifies the two design decisions that most shape the pipeline (splitting IF but not MEM, and resolving branches in MEM), works through the hazard/forwarding network, the cache hierarchy and its address arithmetic, and the branch predictor.

---

## 1. Pipeline overview

The pipeline has **six stages**:

```
IF1  ->  IF2  ->  ID  ->  EX  ->  MEM  ->  WB
```

Instruction fetch is split into two physical stages (**IF1** and **IF2**) to accommodate a *synchronous-read* instruction cache; the reasoning is developed in Section 4. The remaining stages — decode (**ID**), execute (**EX**), memory (**MEM**), and write-back (**WB**) — are the classic RISC pipeline stages. Branch resolution and the data-cache access both live in **MEM**.

The stage boundaries are registered by the pipeline latches `if1_if2`, `if_id`, `id_ex`, `ex_mem`, and `mem_wb`. Under ideal conditions the pipeline sustains a throughput of **one instruction retired per cycle (IPC = 1)**; the per-instruction latency from fetch to write-back is **six cycles**.

### 1.1 Per-stage datapath

**IF1 — `if1_stage`.** Holds the architectural program counter (`ff PC`), a `PC+4` adder, the next-PC selection mux, and the instruction-cache SRAM (`icache_mem`). The next-PC mux is a strict priority network:

```
pc_next = mispredict    ? redirect_pc     // MEM says we went the wrong way (correct-path address)
        : predict_taken ? predict_target  // IF2 predictor says this fetch is a taken branch
        :                 pc + 4;          // sequential
```

The SRAM is *indexed* here using `pc_current[9:5]`, but because the cache read is registered, the *data* only becomes available in the next stage. `halt_pc = en_low | bubble | cache_miss` freezes the PC on a decode-side halt, a load-use bubble, or any cache stall.

**IF2 — `if2_stage`.** Contains the instruction-cache controller FSM (`icache_ctrl`) and the backing instruction memory (`instrmem`). The controller compares the tag delivered by the SRAM against `pc[12:10]`, produces the fetched instruction word (or a NOP on a miss), asserts `cache_miss` to stall on a miss, and drives the refill machinery. The predictor is queried using the IF2 program counter (`pc_IF1IF2`), so the prediction is logically made "in IF2."

**ID — `id_stage`.** Register file (`regfile`), immediate generator (`immgen`), and the main decoder (`controlunit`). The register file has two asynchronous read ports (with a hardwired `x0 = 0`) and one synchronous write port. Because reads are combinational and writes are clocked, a value written by WB in the same cycle it is read in ID is bypassed by the forwarding network (Section 5, hazard 3). The decoder emits every control signal for the downstream stages; on a `bubble` it emits an all-zero (NOP) control word.

**EX — `ex_stage`.** The ALU, the two operand-select muxes (register/PC for the A input, register/immediate for the B input), the operand-forwarding muxes, and the `PC + immediate` adder. The forwarded `rs2` value produced here is what a store later writes to memory, and the address for a load/store (`base + offset`) is computed here — a timing fact that matters for the data cache (Section 4.2).

**MEM — `mem_stage`.** The L1 data cache (`dcache_mem` + `dcache_ctrl`) and its backing DRAM (`dmem`), plus **branch resolution and the branch-predictor update**. This is where the actual branch direction (`ALUResult[0]`) is known, where a misprediction is detected, and where the correct redirect PC, the PHT/GHR update, and the BTB install are generated.

**WB — `wb_stage`.** A 4-to-1 write-back mux selecting among the loaded data, the ALU result, the immediate, and `PC+4`, feeding the register-file write port.

### 1.2 Control encodings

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

### 1.3 What each pipeline register carries

Beyond the usual datapath/control fields, two predictor fields are threaded from fetch all the way to MEM so that the branch predictor can be updated correctly (Section 7):

- `pred_next_pc[31:0]` — the next-PC that fetch actually committed to for this instruction (predicted target if predicted-taken, else `PC+4`).
- `pht_index[9:0]` — the exact Pattern History Table index that was used to predict this instruction.

Both ride through `if_id → id_ex → ex_mem` into `mem_stage`.

---

## 2. Supported instruction set (RV32I + RV32M)

Every instruction below is decoded by `controlunit` and executed by the datapath. `ecall`/`ebreak` are intentionally **not** implemented. A non-standard all-ones word (`0xFFFFFFFF`) is decoded as a custom **HALT** that freezes the PC (used to terminate test programs).

### 2.1 Integer computation — register/immediate (opcode `0010011`)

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

### 2.2 Integer computation — register/register (opcode `0110011`, funct7 `0000000`/`0100000`)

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

### 2.3 M extension (opcode `0110011`, funct7 `0000001`)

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

### 2.4 Control transfer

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

### 2.5 Loads / stores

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

Sub-word extraction (loads) and read-modify-write merging (stores) are performed inside the data-cache controller (Section 6.3), operating on the cached 256-bit block.

### 2.6 Upper-immediate

| Instr | opcode | Operation |
|---|---|---|
| `LUI`   | `0110111` | `rd = imm << 12` |
| `AUIPC` | `0010111` | `rd = PC + (imm << 12)` |

---

## 3. Instruction encoding and immediate generation

`immgen` reconstructs the sign-extended immediate for every instruction format from the raw instruction word using an opcode `casex`:

- **I-type** (`ADDI…`, loads, `JALR`): `{{21{i[31]}}, i[30:20]}`
- **S-type** (stores): `{{21{i[31]}}, i[30:25], i[11:7]}`
- **B-type** (branches): `{{20{i[31]}}, i[7], i[30:25], i[11:8], 1'b0}` (implicit LSB 0)
- **U-type** (`LUI`, `AUIPC`): `{i[31:12], 12'b0}`
- **J-type** (`JAL`): `{{12{i[31]}}, i[19:12], i[20], i[30:25], i[24:21], 1'b0}`

The immediate generator is purely combinational and is checked independently against a golden sign-extension model over both directed corner cases and 500 randomized vectors.

---

## 4. Why the fetch stage is split into two, but the memory stage is not

This asymmetry is the single most important structural decision in the pipeline, and it follows directly from *where the address for a cache access is produced relative to the stage that needs the data*.

### 4.1 The instruction cache forces IF into two stages

The instruction cache SRAM (`icache_mem`) is a **synchronous-read** memory: the index is presented on one clock edge and the line comes out registered on the next. This is deliberate — synchronous-read SRAM/block-RAM is what real caches (and FPGA BRAMs) actually are, and it keeps the read out of the combinational critical path.

But the address the instruction cache needs *is the program counter*, and the PC is produced in the very same front-end stage that consumes the fetched instruction. With a single-cycle IF stage you would have to either (a) make the cache combinational-read (defeating the point and lengthening the critical path), or (b) accept that the instruction arrives a cycle late and stall every fetch. Splitting fetch resolves this cleanly:

- **IF1** presents `pc_current[9:5]` to the SRAM (launches the read) and computes `PC+4`.
- **IF2** receives the registered line one cycle later, does tag comparison / hit detection in `icache_ctrl`, and delivers the instruction word.

The result is a fully pipelined front end that sustains one fetch per cycle out of a synchronous-read cache, at the cost of one extra cycle of *fetch latency* (which only shows up as a one-slot-deeper misprediction pipe, not as reduced throughput).

### 4.2 The memory stage does not need splitting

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

### 4.3 Branch resolution in MEM (and its consequence)

Branches are resolved in **MEM**, not EX. The comparator result `ALUResult[0]` is available at the end of EX, but the redirect is taken in MEM (`mem_stage` computes `redirect_pc` and `mispredict`). This keeps branch operands on the same forwarding paths as ordinary ALU operands and unifies every PC-redirect at a single point.

The cost is a **deeper misprediction penalty**: when a branch is in MEM, the four younger instructions occupying EX, ID, IF2 and IF1 are on the wrong path and must be flushed — a **4-cycle** bubble on every misprediction. This is precisely why a dynamic branch predictor pays off so heavily here (Section 7): the term it attacks is the largest CPI adder in the machine.

---

## 5. Hazards, forwarding, and interlocks

The pipeline resolves all read-after-write (RAW) data hazards by forwarding, and covers the one hazard that forwarding cannot (load-use) with a single-cycle interlock. `forwardunit` is purely combinational; `hazardunit` produces only the load-use bubble (branch flushes are generated in MEM, see Section 7).

### 5.1 The four forwarded hazards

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

### 5.2 The load-use interlock (stall + bubble)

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

## 6. Memory hierarchy: direct-mapped L1 caches

Both L1 caches are **1 KB, direct-mapped, with 32-byte (8-word) blocks**, giving **32 lines**. They sit in front of 8 KB behavioral backing memories. The instruction cache is read-only; the data cache is **write-back with write-allocate**.

Each cache is built from two cooperating pieces: a **synchronous-read SRAM** that physically stores the lines (`icache_mem` / `dcache_mem`), and a **controller FSM** (`icache_ctrl` / `dcache_ctrl`) that performs tag comparison, drives the hit/miss decision, sequences refills and evictions, and produces the stall signal. Understanding the caches is mostly understanding how those two pieces hand data back and forth across a clock edge.

### 6.1 Geometry and address decomposition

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

Both SRAMs are synchronous-read with a **write-first bypass**: if the same index is written and read on one edge, the read returns the just-written line. This is essential to the refill sequence — it guarantees that the block written into a line during a refill is visible to the very next access to that line without an extra cycle, so the fill and the resume overlap rather than serialize.

### 6.2 Instruction cache — controller, states, and data flow

`icache_ctrl` is a three-state Moore-ish FSM: **NORUN → IDLE → REFILL**. Its combinational block derives, every cycle, the block-aligned fetch address (`block_base_addr = {pc[31:5], 5'b0}`), the requested word offset (`pc[4:2]`), the tag (`pc[12:10]`), and `hit = valid_cache && (tag_cache == pc[12:10])`. The outputs it drives are `Instr` (the word handed to decode), `cache_miss` (the front-end stall), `imemRE` (a read request to the backing memory), `imem_addr`, and the cache-write group `cacheWE` / `cache_wr_index` / `cache_refill`.

- **NORUN** is entered on reset and lasts exactly one cycle. It exists purely so the *first* state the controller acts in is IDLE, never REFILL — a cold-start guard that stops the controller from writing the garbage line the SRAM emits on the very first cycle. It drives `Instr = NOP`, `cache_miss = 0`, `imemRE = 0`, `cacheWE = 0`, then unconditionally advances to IDLE.

**Fetch that hits — the common case (zero stall).**

1. *Cycle T (IF1).* `pc_current` is the address being fetched. `icache_mem` is indexed with `pc_current[9:5]`; the synchronous read is launched. The PC advances to `PC+4` (or a redirect/prediction target) for the next cycle.
2. *Cycle T+1 (IF2).* The SRAM presents the registered line on `cache_data`. `icache_ctrl` is in **IDLE**. It computes `hit`. On a hit it selects the requested word straight out of the 8-word line, `Instr = block_cache[pc[4:2]*32 +: 32]`, drives `cache_miss = 0`, `imemRE = 0`, `cacheWE = 0`, and the instruction is latched into IF/ID at the end of the cycle. The FSM stays in IDLE. No stall, one instruction fetched per cycle.

**Fetch that misses — refill (one stall cycle).**

1. *Cycle T (IF1).* Same as above: SRAM indexed with `pc_current[9:5]`, read launched.
2. *Cycle T+1 (IF2), IDLE, `hit == 0`.* The controller cannot supply the instruction, so it **injects a NOP** (`Instr = NOP`) into decode and asserts **`cache_miss = 1`**. That stall signal freezes the PC and the IF1/IF2 and IF/ID registers (`halt_pc`/`stall`), so no younger fetch is lost. Simultaneously it asserts **`imemRE = 1`** and drives **`imem_addr = block_base_addr`**, launching a read of the full 32-byte block from `instrmem`. The FSM transitions **IDLE → REFILL**.
3. *Cycle T+2 (IF2), REFILL.* `instrmem` now presents the 256-bit block on `imem_data`. The controller does two things at once. First, it **forwards the requested word directly to decode** — `Instr = imem_data[pc[4:2]*32 +: 32]` — and drops `cache_miss = 0`, so the previously-missing instruction is delivered this cycle rather than waiting for the fill to complete. Second, it asserts **`cacheWE = 1`**, `cache_wr_index = pc[9:5]`, and `cache_refill = {1'b1, tag, imem_data}`, so on the next edge the line is written into `icache_mem`. The write-first bypass means the block is resident and visible immediately afterward. The FSM returns **REFILL → IDLE**.

The net cost of an instruction-cache miss is therefore **one stall cycle** (the IDLE-miss cycle); the REFILL cycle does useful work (it delivers the instruction and installs the line in parallel). Every subsequent fetch that lands in the same 32-byte block hits — this is where the 8-word block size pays off, converting one compulsory miss into seven guaranteed neighbours' hits.

### 6.3 Data cache — controller, states, and data flow (write-back / write-allocate)

`dcache_ctrl` is a four-state FSM: **NORUN → IDLE → {EVICT, REFILL}**, implementing write-back with write-allocate. Its combinational block decomposes the staged address (`addr = ALUResult_in`) into `tag_addr = addr[12:10]`, `index_addr = addr[9:5]`, `word_offset = addr[4:2]`, `byte_offset = addr[1:0]`, plus `block_base_addr` (the requested block, aligned) and `evict_addr = {tag_cache, index_addr, 5'b0}` (the *victim's* own address, aligned). From the resident line it derives `valid_cache`, `dirty_cache`, `tag_cache`; from those, `hit = valid_cache && (tag_cache == tag_addr)` and `evict = valid_cache && dirty_cache`. `mem_op = dmemRE_in || dmemWE_in`.

Two helper functions do all the narrow-access work: `load_data(block, word, byte, mode)` extracts and sign/zero-extends the addressed byte/half/word for `LB/LH/LW/LBU/LHU`, and `write_block(block, word, byte, mode, store_data)` splices the new byte/half/word into the correct lane of a 256-bit block for `SB/SH/SW` (a read-modify-write on the block). The backing DRAM (`dmem`) only ever sees whole 256-bit block transfers; every sub-word concern lives in the controller.

A store's data (`st_fwrd_data`) is captured into **`st_fwrd_data_latch`** while the FSM is in IDLE, so that the value to be written survives the multi-cycle miss sequence and is available to `write_block` during REFILL.

The outputs the controller drives are `data` (the load result forwarded toward WB), `cache_miss` (the pipeline stall), `dmemRE_out`/`dmemWE_out`/`dmem_addr`/`dmem_wr_data` (the backing-memory access), and the cache-write group `cacheWE`/`cache_wr_index`/`cache_refill`.

**Read hit (zero stall).**

1. *Cycle T (EX).* The ALU computes `addr = base + offset`. `dcache_mem` is indexed with the *un-staged* `ALUResult_EX[9:5]`, launching the synchronous read a cycle early.
2. *Cycle T+1 (MEM), IDLE, `mem_op & hit`.* The line is on `cache_data`. For a read (`dmemRE_in`), the controller drives `cacheWE = 0`, `dmemRE_out = dmemWE_out = 0` (the DRAM is not touched — the whole point of a cache hit), and `data = load_data(block_cache, word_offset, byte_offset, dmemMode)`. `cache_miss = 0`. `data → memData → MEM/WB → WB` write-back mux (`regSEL = 00`). The FSM stays in IDLE.

**Write hit (zero stall, sets dirty).**

1. Same EX probe as above.
2. *Cycle T+1 (MEM), IDLE, `mem_op & hit`, write.* The controller asserts **`cacheWE = 1`** and builds the merged line `cache_refill = {valid=1, dirty=1, tag_addr, write_block(block_cache, …, st_fwrd_data)}`, marking it **dirty**. On the next edge `dcache_mem` writes that line at `cache_wr_index = index_addr`. The DRAM is untouched — under write-back, a store hit only mutates the cached copy; the backing memory is not updated until the line is evicted. `cache_miss = 0`, no stall.

**Clean miss — write-allocate refill (one stall cycle).** "Clean" means the resident line is invalid, or valid with a *different* tag but not dirty, so nothing needs to be written back before refilling.

1. *Cycle T+1 (MEM), IDLE, `mem_op & !hit & !evict`.* Assert **`cache_miss = 1`** (stall), `cacheWE = 0`, **`dmemRE_out = 1`**, `dmem_addr = block_base_addr` — launch a read of the requested block from DRAM. Latch the store data into `st_fwrd_data_latch`. FSM **IDLE → REFILL**.
2. *Cycle T+2 (MEM), REFILL.* `block_dmem` holds the block. Drop `cache_miss = 0`. Assert **`cacheWE = 1`**. If this was a **read** miss: `data = load_data(block_dmem, …)` is forwarded to WB and `cache_refill = {1, 0, tag_addr, block_dmem}` installs the line **clean**. If it was a **write** miss (write-allocate): `cache_refill = {1, 1, tag_addr, write_block(block_dmem, …, st_fwrd_data_latch)}` installs the block with the store already merged in and the line marked **dirty**. FSM **REFILL → IDLE**. Cost: **1 stall cycle**.

**Dirty miss — evict then refill (two stall cycles).** The resident line is valid *and* dirty, so its contents must be written back before its slot can be reused.

1. *Cycle T+1 (MEM), IDLE, `mem_op & !hit & evict`.* Assert **`cache_miss = 1`**. Begin the write-back: **`dmemWE_out = 1`**, `dmem_addr = evict_addr` (the *victim's* aligned address), `dmem_wr_data = block_cache` — the whole dirty block is written to DRAM on the coming edge. `dmemRE_out = 0`. Latch store data. FSM **IDLE → EVICT**.
2. *Cycle T+2 (MEM), EVICT.* The victim has been written back. Keep `cache_miss = 1` (still stalled). Now turn the DRAM around to fetch the wanted block: **`dmemRE_out = 1`**, `dmem_addr = block_base_addr`, `dmemWE_out = 0`. FSM **EVICT → REFILL**.
3. *Cycle T+3 (MEM), REFILL.* Identical to the clean-miss REFILL: forward the load result (read) or merge the store (write), install the line (`cacheWE = 1`, clean for a read, dirty for a write), and drop `cache_miss = 0`. FSM **REFILL → IDLE**. Cost: **2 stall cycles** (IDLE-miss + EVICT).

Throughout any multi-cycle miss the offending load/store is held in MEM by `cache_miss`, which stalls every upstream stage; because the D-cache index comes from the frozen EX result, the same line is re-probed each cycle, so the controller sees a stable `cache_data`/`hit`/`evict` picture. The stalled instruction also must not write the register file while it waits, so `mem_stage` gates its write-back controls to zero on `cache_miss` (a NOP-into-WB), preventing a spurious commit during the stall.

### 6.4 A note on backing-memory latency

The backing memories (`instrmem`, `dmem`) are modeled as single-cycle behavioral arrays, so the miss penalties above (1–2 cycles) reflect only the controller's FSM transition overhead, not a realistic DRAM latency of tens to hundreds of cycles. The cache *structure* — tags, valid/dirty bits, block granularity, write-back/allocate, eviction — is fully realistic; only the DRAM timing is idealized. The AMAT analysis in Section 8 is written so that a realistic penalty can be substituted directly.

---

## 7. Dynamic branch prediction: Gshare + Branch Target Buffer (BTB)

Because branches resolve in MEM, a misprediction costs a 4-cycle flush. To recover most of that, the core predicts branch **direction** *and* **target** in the fetch stage and only flushes when the prediction turns out wrong. Two structures cooperate, wrapped by `branch_predictor`:

- **Gshare** (`gshare`) answers *"will this conditional branch be taken?"* — the direction.
- **Branch Target Buffer / BTB** (`btb`) answers *"is the PC I'm fetching a known control-transfer instruction, and if so, where does it go?"* — recognition and target.

Neither structure alone is enough: the BTB supplies the address to redirect to (you cannot jump without a target), while Gshare supplies the taken/not-taken decision for conditional branches. A prediction fires only when they agree that this fetch is a taken transfer.

### 7.1 Gshare — GHR and PHT

- **GHR (Global History Register): 10 bits.** A shift register holding the outcomes (1 = taken, 0 = not-taken) of the last 10 committed conditional branches. Global history lets the predictor learn *correlations* between branches (e.g. "if the last two branches were taken, this one usually is too").
- **PHT (Pattern History Table): 1024 entries of 2-bit saturating counters** (2^10 entries, 2048 bits total). Each counter encodes a confidence level: `00` strongly-not-taken, `01` weakly-not-taken, `10` weakly-taken, `11` strongly-taken. The MSB is the prediction; the two-bit hysteresis means a single surprising outcome (e.g. the one non-taken iteration when a loop exits) does not immediately flip a well-established prediction. Counters reset to `01` (weakly-not-taken), so a never-seen branch predicts not-taken, matching the sequential fall-through default.
- **Index:** `pht_index = GHR ^ pc[11:2]`. XOR-ing global history with the branch address (the "gshare" hash) spreads different (history, PC) contexts across different counters, so two branches — or the same branch under two different histories — do not alias onto and thrash a single counter. `pc[11:2]` is used because instructions are 4-byte aligned, so `pc[1:0]` is always zero and carries no information.
- **Prediction output:** `pht_taken = PHT[pht_index][1]`, a purely combinational read.

### 7.2 Branch Target Buffer — recognition and target

The BTB is a small tagged cache of control-transfer instructions. Each of its **32 entries** holds `{ valid, is_cond, tag(25), target(32) }`:

- **Index** `pc[6:2]` selects one of 32 entries; **tag** `pc[31:7]` is stored and compared. `hit = valid[index] && (tag[index] == pc[31:7])`. The tag check is what makes the target trustworthy: a hit means *this exact PC* was previously a taken transfer, so the stored `target` is the address it went to. Without the tag, two different PCs sharing `pc[6:2]` would return each other's targets.
- **`is_cond`** records whether the entry is a conditional branch (whose direction must come from the PHT) or an unconditional jump (always taken whenever recognized). This is why the BTB, not just the PHT, is consulted for direction: an unconditional `JAL` is predicted taken on a BTB hit regardless of any counter.
- **`target`** is the resolved destination (`PC+imm` for a taken branch or `JAL`, `rs1+imm` for a `JALR`).

### 7.3 Predict data flow (in IF2)

The predictor is instantiated at the top level but is driven by the **IF2** program counter (`pc_IF1IF2`), so a prediction is logically produced in IF2 for the instruction being fetched there. The combinational prediction is:

```verilog
taken        = enable_bp && btb_hit && (!btb_is_cond || pht_taken);
target_out   = btb_target;
pred_next_pc = taken ? btb_target : PC_4;      // PC_4 == pc_IF1IF2 + 4
```

with `enable_bp = !cache_miss && !bubble_HU` gating the whole thing off during any stall, so the predictor never redirects a frozen front end. Walking one taken prediction:

1. *Cycle T (IF1).* PC = A is being fetched from the instruction cache.
2. *Cycle T+1 (IF2).* `pc_IF1IF2 = A`. In parallel, Gshare computes `pht_index = GHR ^ A[11:2]` and reads `pht_taken`, and the BTB indexes `A[6:2]`, compares its tag against `A[31:7]`, and produces `btb_hit`, `btb_target`, `btb_is_cond`. If this resolves to `taken` (BTB hit, and either unconditional or PHT-taken), three things happen at once:
   - **The PC is redirected.** `predict_taken` and `predict_target = btb_target` feed IF1's next-PC mux, so the next fetch (cycle T+2) is the predicted target, not `A+4`.
   - **The wrong-path fetch is squashed.** IF1 had already fetched `A+4` sequentially in cycle T+1; that instruction is on the wrong path. `predict_squash` flushes the IF1/IF2 register, and the instruction-cache SRAM is told to emit a NOP on the `predict_taken` cycle, so no stale sequential word leaks into decode. This costs exactly **one bubble**.
   - **The prediction is recorded for later checking.** `pred_next_pc` (the address fetch actually committed to) and `pht_index` (the counter that produced the decision) are latched into IF/ID alongside branch A and threaded down `id_ex → ex_mem → mem_stage`.

If the prediction is not-taken (BTB miss, or a conditional whose counter says not-taken), nothing is redirected or squashed, `pred_next_pc = A+4`, and fetch simply continues sequentially — zero bubbles.

The next-PC priority in IF1 (`mispredict > predict_taken > PC+4`) guarantees that if MEM signals a correct-path redirect in the same cycle IF2 makes a speculative prediction, the older, known-correct MEM redirect wins.

### 7.4 Resolve and update data flow (in MEM)

When the control instruction reaches MEM its operands have flowed through the ALU, so the true outcome is known:

```verilog
is_ctrl      = (pcSEL==11) || (pcSEL==10) || (pcSEL==01);      // branch, JAL, JALR
branch_taken = (pcSEL==11) ? ALUResult[0] : (is_ctrl ? 1 : 0); // jumps always taken
redirect_pc  = (pcSEL==01) ? ALUResult             // JALR: (rs1+imm)&~1
             : (pcSEL==10) ? PC_Imm                // JAL:  pc+imm
             : (pcSEL==11 && ALUResult[0]) ? PC_Imm // taken branch: pc+imm
             :               PC_4;                  // not-taken / fall-through
mispredict   = is_ctrl && (redirect_pc != pred_next_pc);       // did fetch go the wrong way?
```

The check is deliberately uniform: `redirect_pc` is the address the instruction *should* have gone to, and `pred_next_pc` (threaded from IF2) is the address fetch *actually* went to. A single inequality catches every failure mode — wrong direction, a stale `JALR` target, and a cold branch that was not yet in the BTB (which predicted fall-through). On `mispredict`, `flush_MEM` squashes the four wrong-path instructions in IF1/IF2, IF/ID, ID/EX and EX/MEM, and IF1's PC is redirected to `redirect_pc`. On a correct prediction, nothing is flushed — the speculative path was right and simply continues.

Any control instruction that reaches MEM is on the correct path (an older mispredict would have flushed it earlier), so it always trains the predictor. The two structures are trained on **different conditions**, which is intentional:

- **PHT + GHR update only for conditional branches** (`update_en && update_is_cond`). The 2-bit counter at the **threaded** `pht_index` is saturating-incremented if `branch_taken`, decremented otherwise; and `branch_taken` is shifted into the GHR (`GHR <= {GHR[8:0], branch_taken}`). Unconditional jumps carry no directional information, so they are excluded from the history — letting them shift the GHR would only add noise to conditional-branch prediction.
- **The BTB installs on any *taken* control transfer** (`update_btb = is_ctrl && branch_taken`). Taken branches, `JAL`s and `JALR`s all deposit `{valid=1, is_cond=(pcSEL==11), tag=update_pc[31:7], target=redirect_pc}` at `update_pc[6:2]`, where `update_pc = PC_4_in - 4` reconstructs the instruction's own PC. A branch that is never taken never enters the BTB, so it never predicts taken and never wastes an entry.

### 7.5 Committed history, and why the PHT index is threaded

The GHR is **committed**, not speculative: it advances only when a branch *resolves* in MEM, in program order. That choice removes an entire class of complexity — there is no speculative-history checkpoint to snapshot and no repair to perform on a misprediction, because the flushed (younger) instructions never reached MEM and so never touched the GHR. The price is slightly staler history at predict time; the reward is an update path that is simple and provably correct.

Committed history does create one subtlety that the design must handle. Between the cycle a branch is *predicted* (IF2) and the cycle it *commits* (MEM) — a span of several cycles — the GHR can change, because *older* branches ahead of it in the pipe commit in the meantime. If the update recomputed the index from the GHR value present at commit, it would train the wrong counter. This is exactly why `pht_index` is **captured at prediction time and threaded down the pipeline** with the branch: the MEM-stage update writes back to the precise counter that produced the prediction, no matter how the GHR has moved since. That threaded index is what makes committed-history Gshare correct in a pipeline with a multi-cycle predict-to-commit distance.

### 7.6 Worked example — a loop's backward branch

Consider a `bne` that closes a loop (taken on every iteration except the last):

- **First iteration (cold).** The BTB has no entry for this PC, so the predictor says not-taken and fetch falls through. In MEM the branch resolves taken → **misprediction** → 4-cycle flush and redirect to the loop top. The update installs a BTB entry `{target = loop top, is_cond = 1}`, nudges the PHT counter `01 → 10`, and shifts a `1` into the GHR.
- **Steady state.** Once the GHR has filled with the loop's own outcomes it stops changing, so `pht_index` for this branch stabilizes and its counter saturates toward `11` (strongly-taken). Now every iteration hits the BTB and reads a taken counter → **predict taken** → the target is fetched next with a **single-cycle bubble** (the squashed sequential slot), instead of the 4-cycle flush a taken branch would otherwise incur.
- **Loop exit.** On the final iteration the branch is not-taken, but it was predicted taken → **one misprediction** → 4-cycle flush to the fall-through path, PHT decremented, a `0` shifted into the GHR.

So a loop of *N* iterations costs one cold flush at entry, `N-1` single-cycle bubbles in steady state, and one flush at exit — versus `N` full 4-cycle flushes under a predict-not-taken machine. That collapse from `4N` to roughly `N` penalty cycles is the entire point of the predictor, and Section 8 quantifies it.

### 7.7 Cycle-behavior summary

| Event | Penalty |
|---|---|
| Correct not-taken prediction | 0 bubbles |
| Correct taken prediction (BTB hit + PHT taken, correct) | 1 bubble |
| Any misprediction (wrong direction, wrong/stale target, or cold branch) | 4-cycle flush |

Cold branches and returns (a `JALR` whose target changes per call, e.g. a subroutine return) are the main residual mispredictors; a Return Address Stack would be the natural next structure to add.

---

## 8. Performance analysis

All figures are expressed in the standard pipeline-performance vocabulary. The baseline for comparison is the *same* pipeline with each feature removed (a stall-on-every-hazard, predict-not-taken, no-cache machine of equal depth).

### 8.1 Ideal pipeline

At steady state the pipeline retires one instruction per cycle:

```
IPC_ideal = 1        CPI_ideal = 1
```

with a per-instruction latency of 6 cycles. Pipelining the datapath into 6 stages shortens the clock period from the single-cycle critical path (fetch → decode → register read → ALU → memory → write-back, in series) to roughly the slowest single stage (an ALU op or a cache access), so the clock-frequency speedup approaches the stage count while `CPI` stays near 1. The realized throughput is:

```
Throughput = f_clk / CPI     (instructions / second)
```

so every mechanism below is ultimately a fight to keep `CPI` close to 1 without lengthening the critical path.

### 8.2 The CPI model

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

### 8.3 Forwarding: eliminating the RAW stall term

Without forwarding, a RAW dependence would stall the consumer until the producer wrote back — up to **3 bubbles** for a distance-1 dependence (wait for WB), 2 for distance-2, 1 for distance-3. Full forwarding drives all of these to **0**, leaving only the single **load-use** case that no bypass can cover, at **1** bubble. In other words, forwarding removes an `O(3 × dependency_density)` term from CPI and replaces it with the much smaller `f_load_use × 1`.

### 8.4 Branch prediction: attacking the dominant term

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

### 8.5 Caches: average memory access time

Each cache turns a backing-memory access into a single-cycle hit in the common case. In AMAT terms:

```
AMAT = t_hit + miss_rate x miss_penalty
```

The 32-byte (8-word) block size amortizes each miss penalty over up to 8 subsequent accesses to the same block (spatial locality), while loops re-reference resident blocks (temporal locality), so `miss_rate` falls sharply after the compulsory (cold) misses. The write-back/write-allocate data cache additionally minimizes backing-memory *write* traffic: a run of stores to one line produces exactly one memory write (at eviction) instead of one per store, which is the relevant metric when `miss_penalty` is large. With the idealized single-cycle backing memory here `miss_penalty` is 1–2, but the formula and structure carry over unchanged to a realistic multi-cycle memory — only the constant grows.

### 8.6 Putting it together

The features are complementary: forwarding removes the data-hazard term, the caches remove the memory-access term, and the predictor removes most of the (deliberately deep) branch term. What remains near the CPI floor is compulsory cache misses, the occasional load-use bubble, and the residual misprediction rate — all small under locality and a warmed-up predictor, so realized IPC approaches the ideal of 1.

---

## 9. Verification methodology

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

## 10. Building and running

Simulated with Icarus Verilog. From the directory containing the sources:

```sh
# a single module testbench
iverilog -o sim source/ALU.v testbench/ALU_tb.v && vvp sim

# the full core
iverilog -o core source/*.v testbench/TOP_tb.v && vvp core
```

The processor loads its program from `programs/split_instructions.dat` (little-endian, one byte per line). `TOP_tb` prints the final register file, the final PC, and a formatted dump of data memory.

---

## 11. Known simplifications and future work

- **Backing-memory latency** is single-cycle behavioral; cache *miss penalties* are therefore the FSM transition overhead (1–2 cycles), not a realistic DRAM latency. The cache structure and policies are otherwise complete.
- **Committed (non-speculative) GHR.** Predictions use slightly stale global history; a speculative GHR with per-branch checkpoint/repair would raise accuracy at the cost of repair logic (the threaded-index plumbing already carries most of what that would need).
- **No Return Address Stack.** JALR-based returns whose target changes per call are the main residual mispredictors; a RAS is the obvious next addition.
- **`ecall`/`ebreak` and privileged/CSR state are not implemented** — this is a user-mode RV32IM datapath. A custom `0xFFFFFFFF` HALT terminates programs.

---

*RV32IM 6-stage pipeline — instruction & data caches, full forwarding with load-use interlock, and a committed-history Gshare + BTB predictor. Verified module-by-module against golden reference models and end-to-end by architectural-state comparison.*
