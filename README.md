# RISC-16: Multi-Cycle 16-bit RISC Processor in Verilog

A 16-bit RISC processor designed in Verilog and implemented on a Digilent **Nexys 4 DDR**
(Artix-7) FPGA using **Vivado 2024.2**. Each instruction takes four clock cycles controlled
by a finite-state machine: **Fetch → Decode → Execute → Write-back / PC update**.
(This is a multi-cycle design, not a pipelined one.)

Final project for EE 4953 FPGA and HDL, UTSA. The full lab report is
[RISC16_FPGA_Report_JavierUribe.pdf](RISC16_FPGA_Report_JavierUribe.pdf).

## Features
- 16-bit instruction and data paths
- 16 × 16-bit register file (2 read ports, 1 write port)
- ALU: ADD, SUB, AND, OR, XOR, NOT, SLA, SRA (arithmetic right shift)
- Hard-coded instruction ROM (10-instruction demo program)
- 256 × 16-bit data memory, preloaded at addresses 201 and 202
- 4-state FSM controller
- Results shown in decimal on the 8-digit 7-segment display; SW[1:0] picks memory 203, 204 or 205

## Datapath
```mermaid
flowchart LR
  PC[Program Counter] --> IM[Instruction ROM]
  IM --> IR[Instruction Register]
  IR -- opcode --> CTRL[FSM Controller]
  IR -- rs / rt / rd --> RF[Register File 16x16]
  IR -- imm8 --> MUXB{ALU B mux}
  RF -- rt data --> MUXB
  MUXB --> ALU[ALU]
  RF -- rs, or 0 for immediates --> ALU
  ALU -- result / address --> DM[Data Memory 256x16]
  RF -- store data --> DM
  DM --> MUXW{mem_to_reg}
  ALU --> MUXW
  MUXW -- write data --> RF
  DM -- mem203/204/205 --> DISP[BCD + 7-seg driver]
```

## Control FSM
```mermaid
stateDiagram-v2
  [*] --> FETCH
  FETCH --> DECODE: IR <= IMEM[PC]
  DECODE --> EXECUTE
  EXECUTE --> WB_PC: ALU op / memory store
  WB_PC --> FETCH: register write-back, PC <= PC+1
```
The PC advances once per instruction, during WB_PC. Fetch only loads `IMEM[PC]`.

## Instruction formats (16 bits)
| Field | Bits | R-type / NOT / SLA / SRA | LI / LW | SW |
|---|---|---|---|---|
| Opcode | [15:12] | opcode | opcode | opcode |
| rd / source | [11:8] | destination | destination | source register |
| rs / imm[7:4] | [7:4] | rs | imm8[7:4] | imm8[7:4] |
| rt / imm[3:0] | [3:0] | rt (ignored by NOT, SLA, SRA) | imm8[3:0] | imm8[3:0] |

## Instruction set
| Mnemonic | Opcode | Assembly | Operation |
|---|---|---|---|
| ADD | 0000 | ADD rd, rs, rt | R[rd] ← R[rs] + R[rt] |
| SUB | 0001 | SUB rd, rs, rt | R[rd] ← R[rs] − R[rt] |
| AND | 0010 | AND rd, rs, rt | R[rd] ← R[rs] & R[rt] |
| OR  | 0011 | OR rd, rs, rt | R[rd] ← R[rs] \| R[rt] |
| XOR | 0100 | XOR rd, rs, rt | R[rd] ← R[rs] ^ R[rt] |
| NOT | 0101 | NOT rd, rs | R[rd] ← ~R[rs] |
| SLA | 0110 | SLA rd, rs | R[rd] ← R[rs] << 1 |
| SRA | 0111 | SRA rd, rs | R[rd] ← R[rs] >>> 1 (arithmetic) |
| LI  | 1000 | LI rd, imm8 | R[rd] ← zero-extend(imm8) |
| LW  | 1001 | LW rd, imm8 | R[rd] ← DMEM[zero-extend(imm8)] |
| SW  | 1010 | SW rs, imm8 | DMEM[zero-extend(imm8)] ← R[rs] |

SRA is opcode `0111`. The demo word `0111_0011_0111_0000` is `SRA r3, r7`. Opcode `0110` is SLA. Immediates are zero-extended to 16 bits. AND, OR, NOT, and SLA are implemented; the on-board demo ROM does not use them.

## Demo program
| Addr | Instruction | Encoding |
|---|---|---|
| 0 | LW 5, 201 | 1001_0101_1100_1001 |
| 1 | LW 6, 202 | 1001_0110_1100_1010 |
| 2 | ADD 7, 5, 6 | 0000_0111_0101_0110 |
| 3 | SW 7, 203 | 1010_0111_1100_1011 |
| 4 | LI 8, 250 | 1000_1000_1111_1010 |
| 5 | SUB 4, 8, 5 | 0001_0100_1000_0101 |
| 6 | SW 4, 204 | 1010_0100_1100_1100 |
| 7 | SRA 3, 7 | 0111_0011_0111_0000 |
| 8 | XOR 2, 3, 4 | 0100_0010_0011_0100 |
| 9 | SW 2, 205 | 1010_0010_1100_1101 |

Data memory is preloaded with DMEM[201] = 12 and DMEM[202] = 4.
After these ten instructions the architectural result is:

| Location | Value | How |
|---|---|---|
| R5 | 12 | LW from 201 |
| R6 | 4 | LW from 202 |
| R7, DMEM[203] | 16 | 12 + 4 |
| R8 | 250 | LI |
| R4, DMEM[204] | 238 | 250 − 12 |
| R3 | 8 | 16 >>> 1 |
| R2, DMEM[205] | 230 | 8 XOR 238 |

SW[1:0] shows DMEM[203], [204], or [205] in decimal on the 7-segment display: 16, 238, or 230.

## Hazards
None are handled in hardware. The processor runs one instruction at a time over four
states, so there is no overlap between instructions and no pipeline hazards. There are no
branch or jump instructions, so there is no control-hazard logic. The only dependency case
is a register written in WB_PC and read in a later instruction's EXECUTE state, which is safe
because the write happens a full instruction earlier.

## Simulation
`tb/tb_risc16.v` is a self-checking testbench. It runs the hard-coded demo ROM, then a program that uses all 11 opcodes, and checks the PC, every register, and data memory.
```bash
iverilog -g2012 -DSIM -o /tmp/tb_risc16.vvp RISC16_Project.v tb/tb_risc16.v
vvp /tmp/tb_risc16.vvp
```
`-DSIM` enables a simulation-only instruction memory that the testbench loads. Vivado does not define `SIM`, so synthesis still uses the case-statement demo ROM. The top module is still `risc16_top`, with the same ports.

In Vivado: open the project, set `risc16_top` as top, and run Behavioral Simulation.

## Verification approach
- Behavioral simulation in Vivado and on-board checks on the Nexys 4 DDR, with the results read on the 7-segment display (report pp. 10–12).
- `tb/tb_risc16.v` checks the demo program and every opcode against expected register and memory values (Icarus Verilog).
- Planned: a UVM environment (agents, scoreboard, functional coverage).

## Debugging notes (from development)
- 7-segment flicker and wrong values: fixed by changing the display multiplexing and BCD logic.
- Store not updating memory: debugged the ALU output and memory write logic.
- Vivado synthesis errors from misspelled port names: fixed by checking each port against the board constraints.

## Repository layout
```
RISC16_Project.v                      All RTL modules
tb/tb_risc16.v                        Self-checking ISA testbench
RISC16_FPGA_Report_JavierUribe.pdf    Lab report (block diagram, ASM chart, simulation, board photos)
```

## Future work
- [x] Self-checking testbench (`tb/tb_risc16.v`)
- [ ] SystemVerilog assertions and a UVM testbench for the RISC-16
- [ ] Convert to a 5-stage pipelined design with forwarding and hazard detection
- [ ] Add branch instructions and an assembler for the ISA
- [ ] Split modules into separate files; remove `$display` debug statements

## Author
Javier Uribe · [LinkedIn](https://www.linkedin.com/in/javier-uribe3)
