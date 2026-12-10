`timescale 1ns / 1ps
// Self-checking test for the RISC-16 multi-cycle core.
//
// ISA used as the reference (16-bit instructions):
//   [15:12] opcode
//   [11:8]  rd, except SW where this field is the source register
//   [7:4]   rs, or imm8[7:4]
//   [3:0]   rt, or imm8[3:0]  (rt is ignored by NOT, SLA, and SRA)
//   ADD/SUB/AND/OR/XOR  R[rd] = R[rs] op R[rt]
//   NOT/SLA/SRA         R[rd] = op R[rs]
//   LI                  R[rd] = zero_extend(imm8)
//   LW                  R[rd] = DMEM[zero_extend(imm8)]
//   SW                  DMEM[zero_extend(imm8)] = R[src]
//   SRA is arithmetic. SLA shifts left by one, filling with zero.
//
// Run:
//   iverilog -g2012 -DSIM -o /tmp/tb_risc16.vvp RISC16_Project.v tb/tb_risc16.v
//   vvp /tmp/tb_risc16.vvp

module tb_risc16;
    reg         clk;
    reg         rst;
    reg  [15:0] sw;
    wire [7:0]  seg;
    wire [7:0]  an;
    wire [15:0] led;

    integer errors;
    integer nprog;
    integer i;
    integer r;
    integer a;
    integer shown;
    reg [15:0] prog [0:63];
    reg        seen [0:15];
    reg [15:0] golden_reg [0:15];
    reg [15:0] golden_mem [0:255];

    localparam [3:0] OP_ADD = 4'b0000;
    localparam [3:0] OP_SUB = 4'b0001;
    localparam [3:0] OP_AND = 4'b0010;
    localparam [3:0] OP_OR  = 4'b0011;
    localparam [3:0] OP_XOR = 4'b0100;
    localparam [3:0] OP_NOT = 4'b0101;
    localparam [3:0] OP_SLA = 4'b0110;
    localparam [3:0] OP_SRA = 4'b0111;
    localparam [3:0] OP_LI  = 4'b1000;
    localparam [3:0] OP_LW  = 4'b1001;
    localparam [3:0] OP_SW  = 4'b1010;

    risc16_top dut (
        .CLK100MHZ(clk),
        .rst(rst),
        .SW(sw),
        .seg(seg),
        .an(an),
        .LED(led)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    function [15:0] demo_word;
        input integer idx;
        begin
            case (idx)
                0: demo_word = 16'b1001_0101_1100_1001; // LW  r5, 201
                1: demo_word = 16'b1001_0110_1100_1010; // LW  r6, 202
                2: demo_word = 16'b0000_0111_0101_0110; // ADD r7, r5, r6
                3: demo_word = 16'b1010_0111_1100_1011; // SW  r7, 203
                4: demo_word = 16'b1000_1000_1111_1010; // LI  r8, 250
                5: demo_word = 16'b0001_0100_1000_0101; // SUB r4, r8, r5
                6: demo_word = 16'b1010_0100_1100_1100; // SW  r4, 204
                7: demo_word = 16'b0111_0011_0111_0000; // SRA r3, r7
                8: demo_word = 16'b0100_0010_0011_0100; // XOR r2, r3, r4
                9: demo_word = 16'b1010_0010_1100_1101; // SW  r2, 205
                default: demo_word = 16'hxxxx;
            endcase
        end
    endfunction

    task asm_r;
        input [3:0] op;
        input [3:0] rd;
        input [3:0] rs;
        input [3:0] rt;
        begin
            prog[nprog] = {op, rd, rs, rt};
            seen[op] = 1'b1;
            nprog = nprog + 1;
        end
    endtask

    task asm_i;
        input [3:0] op;
        input [3:0] regn;
        input [7:0] imm;
        begin
            prog[nprog] = {op, regn, imm};
            seen[op] = 1'b1;
            nprog = nprog + 1;
        end
    endtask

    task assemble_full;
        integer op;
        integer k;
        begin
            nprog = 0;
            for (op = 0; op < 16; op = op + 1)
                seen[op] = 1'b0;
            // Demo program, same encodings as the instruction ROM.
            asm_i(OP_LW,  4'd5,  8'd201);
            asm_i(OP_LW,  4'd6,  8'd202);
            asm_r(OP_ADD, 4'd7,  4'd5, 4'd6);
            asm_i(OP_SW,  4'd7,  8'd203);
            asm_i(OP_LI,  4'd8,  8'd250);
            asm_r(OP_SUB, 4'd4,  4'd8, 4'd5);
            asm_i(OP_SW,  4'd4,  8'd204);
            asm_r(OP_SRA, 4'd3,  4'd7, 4'd0);
            asm_r(OP_XOR, 4'd2,  4'd3, 4'd4);
            asm_i(OP_SW,  4'd2,  8'd205);
            asm_i(OP_SW,  4'd3,  8'd210);
            // rs and rt fields of the following LI are registers that are
            // already nonzero, so a "reg + imm" load cannot pass.
            asm_i(OP_LI,  4'd1,  8'd1);
            asm_r(OP_ADD, 4'd1,  4'd1, 4'd1);
            asm_i(OP_LI,  4'd9,  8'h15);
            asm_i(OP_SW,  4'd9,  8'd211);
            asm_r(OP_AND, 4'd10, 4'd8, 4'd9);
            asm_r(OP_OR,  4'd11, 4'd8, 4'd9);
            asm_r(OP_XOR, 4'd12, 4'd8, 4'd9);
            asm_r(OP_NOT, 4'd13, 4'd9, 4'd0);
            asm_r(OP_SLA, 4'd14, 4'd9, 4'd0);
            asm_r(OP_SRA, 4'd15, 4'd13, 4'd0);
            asm_i(OP_SW,  4'd10, 8'd212);
            asm_i(OP_SW,  4'd11, 8'd213);
            asm_i(OP_SW,  4'd12, 8'd214);
            asm_i(OP_SW,  4'd13, 8'd215);
            asm_i(OP_SW,  4'd14, 8'd216);
            asm_i(OP_SW,  4'd15, 8'd217);
            // 220 = 0xDC aliases r13/r12, both nonzero. Address must be the
            // immediate itself, and SW must store the [11:8] register.
            asm_i(OP_LW,  4'd0,  8'd220);
            asm_i(OP_SW,  4'd0,  8'd222);
            asm_i(OP_LI,  4'd6,  8'd77);
            asm_i(OP_SW,  4'd6,  8'd221);
            asm_i(OP_LW,  4'd6,  8'd221);
            asm_r(OP_SUB, 4'd5,  4'd1, 4'd6);
            asm_r(OP_SRA, 4'd10, 4'd5, 4'd0);
            asm_i(OP_SW,  4'd5,  8'd218);
            asm_i(OP_SW,  4'd10, 8'd219);
            asm_r(OP_ADD, 4'd14, 4'd10, 4'd1);
            asm_i(OP_SW,  4'd14, 8'd223);
            asm_i(OP_LI,  4'd15, 8'd0);
            asm_r(OP_NOT, 4'd0,  4'd15, 4'd0);
            asm_i(OP_SW,  4'd0,  8'd224);
            for (k = 0; k < 10; k = k + 1) begin
                if (prog[k] !== demo_word(k)) begin
                    errors = errors + 1;
                    $display("FAIL assembler demo word %0d is %h, ROM is %h",
                             k, prog[k], demo_word(k));
                end
            end
        end
    endtask

    task load_imem;
        integer w;
        begin
            for (w = 0; w < 1024; w = w + 1)
                dut.u_imem.mem[w] = (w < nprog) ? prog[w] : 16'h0000;
        end
    endtask

    task init_data;
        integer m;
        begin
            for (m = 0; m < 256; m = m + 1) begin
                dut.u_dmem.memory[m] = 16'h1111;
                golden_mem[m] = 16'h1111;
            end
            dut.u_dmem.memory[201] = 16'd12;
            golden_mem[201] = 16'd12;
            dut.u_dmem.memory[202] = 16'd4;
            golden_mem[202] = 16'd4;
            dut.u_dmem.memory[220] = 16'd42;
            golden_mem[220] = 16'd42;
            dut.u_dmem.memory[225] = 16'd99;
            golden_mem[225] = 16'd99;
        end
    endtask

    task run_n;
        input integer n;
        integer c;
        begin
            @(negedge clk);
            rst = 1'b0;
            for (c = 0; c < (4 * n); c = c + 1)
                @(posedge clk);
            #1;
        end
    endtask

    task check_eq;
        input [15:0] got;
        input [15:0] exp;
        input [8*48-1:0] what;
        begin
            if (got !== exp) begin
                errors = errors + 1;
                if (shown < 40) begin
                    $display("FAIL %0s got %h (%0d) expected %h (%0d)",
                             what, got, got, exp, exp);
                    shown = shown + 1;
                end
            end
        end
    endtask

    task check_regs;
        integer ri;
        reg [8*24-1:0] label;
        begin
            for (ri = 0; ri < 16; ri = ri + 1) begin
                $sformat(label, "R%0d", ri);
                check_eq(dut.u_regfile.registers[ri], golden_reg[ri], label);
            end
        end
    endtask

    task check_mem;
        integer mi;
        reg [8*24-1:0] label;
        begin
            for (mi = 0; mi < 256; mi = mi + 1) begin
                if (dut.u_dmem.memory[mi] !== golden_mem[mi]) begin
                    errors = errors + 1;
                    if (shown < 40) begin
                        $sformat(label, "DMEM[%0d]", mi);
                        $display("FAIL %0s got %h (%0d) expected %h (%0d)",
                                 label, dut.u_dmem.memory[mi], dut.u_dmem.memory[mi],
                                 golden_mem[mi], golden_mem[mi]);
                        shown = shown + 1;
                    end
                end
            end
        end
    endtask

    task check_pc;
        input integer exp;
        begin
            if (dut.u_pc.pc_out !== exp[15:0]) begin
                errors = errors + 1;
                $display("FAIL PC=%0d expected %0d (one increment per instruction)",
                         dut.u_pc.pc_out, exp);
            end else begin
                $display("PC=%0d", dut.u_pc.pc_out);
            end
        end
    endtask

    task show_regs;
        integer ri;
        begin
            $write("REGS:");
            for (ri = 0; ri < 16; ri = ri + 1)
                $write(" %0d:%h", ri, dut.u_regfile.registers[ri]);
            $write("\n");
        end
    endtask

    task clear_golden_regs;
        integer ri;
        begin
            for (ri = 0; ri < 16; ri = ri + 1)
                golden_reg[ri] = 16'h0000;
        end
    endtask

    initial begin
        errors = 0;
        shown = 0;
        rst = 1'b1;
        sw = 16'h0000;
        repeat (2) @(posedge clk);

        $display("=== Phase 1: hard-coded demo ROM ===");
        for (i = 0; i < 10; i = i + 1) begin
            if (dut.u_imem.mem[i] !== demo_word(i)) begin
                errors = errors + 1;
                $display("FAIL demo ROM[%0d]=%h expected %h",
                         i, dut.u_imem.mem[i], demo_word(i));
            end
        end
        init_data();
        run_n(10);
        check_pc(10);
        clear_golden_regs();
        golden_reg[2] = 16'h00e6; // 8 ^ 238
        golden_reg[3] = 16'd8;    // 16 >>> 1
        golden_reg[4] = 16'd238;  // 250 - 12
        golden_reg[5] = 16'd12;
        golden_reg[6] = 16'd4;
        golden_reg[7] = 16'd16;   // 12 + 4
        golden_reg[8] = 16'd250;
        golden_mem[203] = 16'd16;
        golden_mem[204] = 16'd238;
        golden_mem[205] = 16'h00e6;
        check_regs();
        check_mem();
        show_regs();
        $display("After phase 1, errors=%0d", errors);

        $display("=== Phase 2: all 11 opcodes ===");
        rst = 1'b1;
        @(negedge clk);
        assemble_full();
        load_imem();
        init_data();
        run_n(nprog);
        check_pc(nprog);
        clear_golden_regs();
        golden_reg[0]  = 16'hffff;
        golden_reg[1]  = 16'h0002;
        golden_reg[2]  = 16'h00e6;
        golden_reg[3]  = 16'h0008;
        golden_reg[4]  = 16'h00ee;
        golden_reg[5]  = 16'hffb5;
        golden_reg[6]  = 16'h004d;
        golden_reg[7]  = 16'h0010;
        golden_reg[8]  = 16'h00fa;
        golden_reg[9]  = 16'h0015;
        golden_reg[10] = 16'hffda;
        golden_reg[11] = 16'h00ff;
        golden_reg[12] = 16'h00ef;
        golden_reg[13] = 16'hffea;
        golden_reg[14] = 16'hffdc;
        golden_reg[15] = 16'h0000;
        golden_mem[203] = 16'h0010;
        golden_mem[204] = 16'h00ee;
        golden_mem[205] = 16'h00e6;
        golden_mem[210] = 16'h0008;
        golden_mem[211] = 16'h0015;
        golden_mem[212] = 16'h0010;
        golden_mem[213] = 16'h00ff;
        golden_mem[214] = 16'h00ef;
        golden_mem[215] = 16'hffea;
        golden_mem[216] = 16'h002a;
        golden_mem[217] = 16'hfff5;
        golden_mem[218] = 16'hffb5;
        golden_mem[219] = 16'hffda;
        golden_mem[221] = 16'h004d;
        golden_mem[222] = 16'h002a;
        golden_mem[223] = 16'hffdc;
        golden_mem[224] = 16'hffff;
        check_regs();
        check_mem();
        show_regs();
        for (i = 0; i < 11; i = i + 1) begin
            if (!seen[i]) begin
                errors = errors + 1;
                $display("FAIL opcode %b was not in the program", i[3:0]);
            end
        end
        $display("Program length=%0d, errors=%0d", nprog, errors);

        if (errors == 0) begin
            $display("TEST PASSED");
            $finish;
        end else begin
            $display("TEST FAILED: %0d error(s)", errors);
            $fatal(1);
        end
    end
endmodule
