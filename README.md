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
  IR -- imm8 --> MUXB{ALU src mux}
  RF -- rs data --> MUXB
  RF -- rt data --> ALU
  MUXB --> ALU[ALU]
  ALU -- address --> DM[Data Memory 256x16]
  RF -- rs data --> DM
  DM --> MUXW{mem_to_reg}
  ALU --> MUXW
  MUXW -- write data --> RF
  DM -- mem203/204/205 --> DISP[BCD + 7-seg driver]
```

## Control FSM
```mermaid
stateDiagram-v2
  [*] --> FETCH
  FETCH --> DECODE: IR <= IMEM[PC], PC <= PC+1
  DECODE --> EXECUTE
  EXECUTE --> WB_PC: ALU op / memory access
  WB_PC --> FETCH: register write-back, PC <= PC+1
```
> TODO (Javi): confirm whether incrementing the PC in both FETCH and WB_PC is intended.

## Instruction formats (16 bits)
| Field | Bits |
|---|---|
| Opcode | [15:12] |
| rd | [11:8] |
| rs / imm[7:4] | [7:4] |
| rt / imm[3:0] | [3:0] |

## Instruction set (from `controller` and `instr_mem`)
| Mnemonic | Opcode | Operation (as wired in the code) |
|---|---|---|
| ADD | 0000 | R[rd] ← R[rt] + operand_b |
| SUB | 0001 | R[rd] ← R[rt] − operand_b |
| AND | 0010 | R[rd] ← R[rt] & operand_b (in ALU/controller; not in demo ROM) |
| OR  | 0011 | R[rd] ← R[rt] \| operand_b (in ALU/controller; not in demo ROM) |
| XOR | 0100 | R[rd] ← R[rt] ^ operand_b |
| NOT | 0101 | R[rd] ← ~R[rt] (in ALU/controller; not in demo ROM) |
| SLA | 0110 | R[rd] ← R[rt] <<< 1 (in ALU/controller; not in demo ROM) |
| SRA | 0111 | R[rd] ← R[rd] >>> 1 (arithmetic) |
| LI  | 1000 | R[rd] ← imm8 |
| LW  | 1001 | R[rd] ← DMEM[R[rt] + imm8] |
| SW  | 1010 | DMEM[R[rt] + imm8] ← R[rs] |

> TODO (Javi): the ALU's A input is wired to Rt and operand_b (sel 00) is also Rt, so
> R-type ops appear to use Rt twice. Confirm the intended operand mapping and fix the RTL
> or this table.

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
> TODO (Javi): add the expected vs. observed values at 203/204/205 from the board demo.

## Hazards
None are handled in hardware. The processor runs one instruction at a time over four
states, so there is no overlap between instructions and no pipeline hazards. There are no
branch or jump instructions, so there is no control-hazard logic. The only dependency case
is a register written in WB_PC and read in a later instruction's EXECUTE state, which is safe
because the write happens a full instruction earlier.

## Simulation
No testbench is included yet. To simulate with open-source tools:
```bash
iverilog -g2012 -o sim.out RISC16_Project.v tb/tb_risc16.v
vvp sim.out
gtkwave dump.vcd
```
In Vivado: open the project, set `risc16_top` as top, and run Behavioral Simulation.
> TODO (Javi): add `tb/tb_risc16.v` and a waveform screenshot from the report.

## Verification approach
- So far: behavioral simulation in Vivado plus on-board checks on the Nexys 4 DDR, with the results read on the 7-segment display (report pp. 10–12).
- Planned: a self-checking SystemVerilog testbench with a reference model, then a UVM environment (agents, scoreboard, functional coverage) as part of my design verification rotation.

## Debugging notes (from development)
- 7-segment flicker and wrong values: fixed by changing the display multiplexing and BCD logic.
- Store not updating memory: debugged the ALU output and memory write logic.
- Vivado synthesis errors from misspelled port names: fixed by checking each port against the board constraints.

## Repository layout
```
RISC16_Project.v                      All RTL modules
RISC16_FPGA_Report_JavierUribe.pdf    Lab report (block diagram, ASM chart, simulation, board photos)
```

## Future work
- [ ] Self-checking testbench and assertions (SystemVerilog)
- [ ] UVM testbench for the RISC-16
- [ ] Convert to a 5-stage pipelined design with forwarding and hazard detection
- [ ] Add branch instructions and an assembler for the ISA
- [ ] Split modules into separate files; remove `$display` debug statements

## Author
Javier Uribe · [LinkedIn](https://www.linkedin.com/in/javier-uribe3)
