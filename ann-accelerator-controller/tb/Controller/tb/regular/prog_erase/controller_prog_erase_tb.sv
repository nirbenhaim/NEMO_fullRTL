//------------------------------------------------------------------------------
// controller_prog_erase_tb  (Rev 8)
//------------------------------------------------------------------------------
// PROG / ERASE with the external pulse count (pulse_num) and pulse width
// (pulse_width, clk cycles), driven directly on the controller's
// parallel-interface side.  The DUT uses a non-default PULSE_GAP = 2; the
// testbench drives pulse_width = 3 for PROG and 4 for ERASE, plus the
// extremes 1 and 255.
//
//   C1  PROG  pulse_num = 1, 4, 255 (width 3) and 2 pulses of the widest
//       pulse_width 255: pulse count, width = pulse_width, gap PULSE_GAP,
//       train length N*T + (N-1)*G, sel_WL / sel_BL one-hot at the cell
//       (bits SA*16+ROW / PE*64+COL) from PE_SELECT to the end,
//       no READ pulse (no verify), sub-FSM HIZ -> SELECT -> PULSE -> WAIT_ACK
//       -> COMPLETE -> S_IDLE
//  C2  ERASE pulse_num = 1, 3 (width 4) and 3 pulses of width 1: same,
//       ERASE code
//  C3  pulse_num = 0 or pulse_width = 0: PROG and ERASE ignored (never busy,
//       no pulse)
//  C4  pulse_num and pulse_width latched at accept: changing them while busy
//       has no effect
//  C5  op_done handshake: no pulse before op_done in PE_SELECT, no return to
//       idle before op_done in PE_WAIT_ACK
//  C6  op_done never arrives: watchdog abort, op_timeout set, cleared by the
//       next accepted command
// Log: target/Controller/prog_erase/controller_prog_erase_report.txt
//------------------------------------------------------------------------------

`timescale 1ns/1ps

`include "rtl/common/macros.svh"

import ann_arch_pkg::*;
import controller_pkg::*;
import input_buffer_pkg::*;
import parallel_interface_pkg::*;

module controller_prog_erase_tb;

    localparam int CLK_PERIOD = 10;
    localparam int T_P  = 3;      // pulse_width driven for PROG
    localparam int T_E  = 4;      // pulse_width driven for ERASE
    localparam int GAP  = 2;      // PULSE_GAP
    localparam int WDOG = 50;     // OP_DONE_TIMEOUT
    localparam string REPORT_FILE = "target/Controller/prog_erase/controller_prog_erase_report.txt";

    logic clk = 0, rst_n = 0;
    always #(CLK_PERIOD/2) clk = ~clk;

    // Controller inputs
    logic                        valid = 0;
    logic [ACT_WIDTH-1:0]        data = '0;
    logic [WEIGHT_ADDR_WIDTH-1:0] address = '0;
    logic [CMD_WIDTH-1:0]        cmd = CMD_HIZ;
    logic [PULSE_NUM_WIDTH-1:0]  pulse_num = '0;
    logic [PULSE_WIDTH_WIDTH-1:0] pulse_width = '0;
    logic                        op_done;
    logic [ANN_WEIGHT_WIDTH-1:0] weight_read_data = '0;

    // Controller outputs
    logic                        ann_reset, busy, op_timeout, read_match, read_done;
    logic [NUM_WL-1:0]           sel_WL;
    logic [NUM_BL-1:0]           sel_BL;
    logic [2:0]                  pulses;
    logic [BUFFER_ADDR_WIDTH-1:0] buf_reg_add;
    logic [2:0]                  buf_reg_ctrl;
    logic                        buf_read_write;
    logic [BUF_BIT_SEL_WIDTH-1:0] buf_bit_sel;
    logic [BUFFER_DATA_WIDTH-1:0] buf_data_out;
    logic [ANN_WEIGHT_WIDTH-1:0] read_data;

    ann_controller #(
        .PULSE_GAP       (GAP),
        .OP_DONE_TIMEOUT (WDOG)
    ) dut (
        .clk(clk), .rst_n(rst_n),
        .valid(valid), .data(data), .address(address), .cmd(cmd),
        .pulse_num(pulse_num), .pulse_width(pulse_width),
        .ann_reset(ann_reset), .op_done(op_done), .sel_WL(sel_WL), .sel_BL(sel_BL), .sel_COL_MUX(), .pulses(pulses), .analog_data_clk(),
        .weight_read_data(weight_read_data),
        .buf_reg_add(buf_reg_add), .buf_reg_ctrl(buf_reg_ctrl), .buf_read_write(buf_read_write),
        .buf_bit_sel(buf_bit_sel), .buf_data_out(buf_data_out),
        .buf_lanes('0),
        .inf_start(), .dsa_clear(), .tree_start(), .col_sel(), .compute_done(),
        .op_timeout(op_timeout),
        .read_data(read_data), .read_match(read_match), .read_done(read_done), .read_addr(),
        .busy(busy)
    );

    //--------------------------------------------------------------------------
    // Mock core: op_done in PE_SELECT / PE_WAIT_ACK after op_delay cycles
    // (op_delay < 0: never)
    //--------------------------------------------------------------------------
    int op_delay = 0;
    int wait_cnt = 0;
    always @(posedge clk) begin
        if (busy && (dut.pe_state == PE_SELECT || dut.pe_state == PE_WAIT_ACK)) wait_cnt <= wait_cnt + 1;
        else wait_cnt <= 0;
    end
    assign op_done = (op_delay >= 0) && busy &&
                     (dut.pe_state == PE_SELECT || dut.pe_state == PE_WAIT_ACK) &&
                     (wait_cnt >= op_delay);

    //--------------------------------------------------------------------------
    // Monitor: pulses, widths, gaps, selectors, sub-FSM order
    //--------------------------------------------------------------------------
    int fd;
    int n_pass = 0, n_fail = 0;

    function automatic void check(input bit cond, input string msg);
        if (cond) begin n_pass++; $fdisplay(fd, "PASS: %s", msg); end
        else begin n_fail++; $fdisplay(fd, "FAIL: %s  (t=%0t)", msg, $time); $display("FAIL: %s", msg); end
    endfunction

    int n_prog, n_erase, n_read, act_cyc, first_act, last_act, width_err, gap_err, word_err, busy_cyc;
    int pulse_before_done, cyc;
    int run_len, hiz_len;
    int exp_w;                    // expected pulse width of the current command
    logic [2:0] mon_q;
    logic [WEIGHT_ADDR_WIDTH-1:0] exp_addr;
    pe_state_t seen [$];

    task automatic clear_mon();
        n_prog = 0; n_erase = 0; n_read = 0; act_cyc = 0; first_act = -1; last_act = -1;
        width_err = 0; gap_err = 0; word_err = 0; busy_cyc = 0; pulse_before_done = 0;
        run_len = 0; hiz_len = 0; mon_q = '0; seen.delete();
    endtask

    initial clear_mon();

    always @(posedge clk) begin
        cyc++;
        if (busy) begin
            busy_cyc++;
            // selectors: the cell's WL / BL only, from the cycle after accept
            if (dut.pe_state != PE_HIZ &&
                (sel_WL !== NUM_WL'(1) << wl_index(exp_addr) ||
                 sel_BL !== NUM_BL'(1) << bl_index(exp_addr))) word_err++;
            if (seen.size() == 0 || seen[$] != dut.pe_state) seen.push_back(dut.pe_state);
        end
        if (pulses !== mon_q) begin
            if ((mon_q == PULSE_MODE_PROG || mon_q == PULSE_MODE_ERASE) && run_len != exp_w) width_err++;
            if (pulses != PULSE_MODE_HIZ && mon_q == PULSE_MODE_HIZ && (n_prog + n_erase) > 0 && hiz_len != GAP)
                gap_err++;
            if (pulses == PULSE_MODE_PROG)  n_prog++;
            if (pulses == PULSE_MODE_ERASE) n_erase++;
            if (pulses == PULSE_MODE_READ)  n_read++;
            run_len = 0; hiz_len = 0;
        end
        run_len++;
        if (pulses == PULSE_MODE_HIZ) hiz_len++;
        mon_q = pulses;
        if (pulses == PULSE_MODE_PROG || pulses == PULSE_MODE_ERASE) begin
            act_cyc++;
            if (first_act < 0) first_act = cyc;
            last_act = cyc;
        end
    end

    //--------------------------------------------------------------------------
    // Drive one command beat
    //--------------------------------------------------------------------------
    task automatic send(input logic [CMD_WIDTH-1:0] c, input logic [7:0] d,
                        input logic [WEIGHT_ADDR_WIDTH-1:0] a);
        @(negedge clk);
        valid = 1; cmd = c; data = d; address = a;
        @(negedge clk);
        valid = 0; cmd = CMD_HIZ; data = '0; address = '0;
    endtask

    task automatic wait_idle();
        int n;
        n = 0;
        @(posedge clk);
        while (busy && n < 100000) begin @(posedge clk); n++; end
        if (busy) $fatal(1, "wait_idle timeout");
        repeat (3) @(posedge clk);
    endtask

    task automatic run_pe(input logic [CMD_WIDTH-1:0] c, input int n, input int w, input logic [7:0] d,
                          input logic [WEIGHT_ADDR_WIDTH-1:0] a);
        string nm;
        int t;
        int exp_len;
        nm = (c == CMD_PROG) ? "PROG" : "ERASE";
        t  = w;
        exp_len = n * t + (n - 1) * GAP;
        $fdisplay(fd, "\n--- %s pulse_num=%0d pulse_width=%0d payload=0x%02h addr=0x%04h ---", nm, n, w, d, a);
        clear_mon();
        exp_addr = a; exp_w = w;
        pulse_num = PULSE_NUM_WIDTH'(n); pulse_width = PULSE_WIDTH_WIDTH'(w);
        send(c, d, a);
        wait_idle();
        check(((c == CMD_PROG) ? n_prog : n_erase) == n && ((c == CMD_PROG) ? n_erase : n_prog) == 0,
              $sformatf("%s: %0d pulses (pulse_num = %0d)", nm, (c == CMD_PROG) ? n_prog : n_erase, n));
        check(width_err == 0 && act_cyc == n * t, $sformatf("%s: every pulse %0d cycles wide = pulse_width (%0d active cycles)", nm, t, act_cyc));
        check(gap_err == 0, $sformatf("%s: %0d HIZ cycles between pulses", nm, GAP));
        check(last_act - first_act + 1 == exp_len,
              $sformatf("%s: train length %0d cycles (expected N*T + (N-1)*G = %0d)", nm, last_act - first_act + 1, exp_len));
        check(n_read == 0, $sformatf("%s: no READ pulse (no verify step)", nm));
        check(word_err == 0, $sformatf("%s: sel_WL bit %0d / sel_BL bit %0d only, from PE_SELECT on", nm,
                                       wl_index(a), bl_index(a)));
        check(seen.size() == 5 && seen[0] == PE_HIZ && seen[1] == PE_SELECT && seen[2] == PE_PULSE &&
              seen[3] == PE_WAIT_ACK && seen[4] == PE_COMPLETE,
              $sformatf("%s: sub-FSM HIZ -> SELECT -> PULSE -> WAIT_ACK -> COMPLETE (%0d states)", nm, seen.size()));
        check(dut.state == S_IDLE && !op_timeout, $sformatf("%s: back to S_IDLE, no error", nm));
    endtask

    //--------------------------------------------------------------------------
    // Stimulus
    //--------------------------------------------------------------------------
    initial begin
        fd = $fopen(REPORT_FILE, "w");
        if (!fd) $fatal(1, "cannot open %s", REPORT_FILE);
        $fdisplay(fd, "// controller_prog_erase_tb: pulse_width PROG=%0d ERASE=%0d (+1, 255), PULSE_GAP=%0d OP_DONE_TIMEOUT=%0d",
                  T_P, T_E, GAP, WDOG);
        repeat (4) @(posedge clk);
        rst_n = 1;
        repeat (4) @(posedge clk);

        // C1 / C2
        run_pe(CMD_PROG,  1,   T_P, 8'h00, pack_ann_addr(2'd0, 4'd0,  4'd0,  6'd0));
        run_pe(CMD_PROG,  4,   T_P, 8'h5A, pack_ann_addr(2'd3, 4'd15, 4'd15, 6'd63));
        run_pe(CMD_PROG,  255, T_P, 8'hC3, pack_ann_addr(2'd1, 4'd6,  4'd9,  6'd21));
        run_pe(CMD_PROG,  2,   255, 8'h11, pack_ann_addr(2'd2, 4'd5,  4'd7,  6'd33));   // widest pulse
        run_pe(CMD_ERASE, 1,   T_E, 8'h00, pack_ann_addr(2'd2, 4'd1,  4'd2,  6'd3));
        run_pe(CMD_ERASE, 3,   T_E, 8'hFF, pack_ann_addr(2'd0, 4'd8,  4'd4,  6'd40));
        run_pe(CMD_ERASE, 3,   1,   8'h22, pack_ann_addr(2'd1, 4'd2,  4'd3,  6'd4));    // narrowest pulse

        // C3: pulse_num = 0 or pulse_width = 0
        $fdisplay(fd, "\n--- pulse_num = 0 / pulse_width = 0 ---");
        clear_mon();
        pulse_num = '0; pulse_width = 8'(T_P);
        send(CMD_PROG,  8'h00, pack_ann_addr(2'd1, 4'd1, 4'd1, 6'd1));
        repeat (5) @(posedge clk);
        send(CMD_ERASE, 8'h00, pack_ann_addr(2'd1, 4'd1, 4'd1, 6'd1));
        repeat (30) @(posedge clk);
        check(busy_cyc == 0 && n_prog == 0 && n_erase == 0, "PROG / ERASE with pulse_num = 0: never busy, no pulse");
        clear_mon();
        pulse_num = 8'd3; pulse_width = '0;
        send(CMD_PROG,  8'h00, pack_ann_addr(2'd1, 4'd1, 4'd1, 6'd1));
        repeat (5) @(posedge clk);
        send(CMD_ERASE, 8'h00, pack_ann_addr(2'd1, 4'd1, 4'd1, 6'd1));
        repeat (30) @(posedge clk);
        check(busy_cyc == 0 && n_prog == 0 && n_erase == 0, "PROG / ERASE with pulse_width = 0: never busy, no pulse");

        // C4: latched pulse_num / pulse_width
        $fdisplay(fd, "\n--- pulse_num / pulse_width latched at accept ---");
        clear_mon();
        exp_addr = pack_ann_addr(2'd2, 4'd2, 4'd2, 6'd2); exp_w = 6;
        pulse_num = 8'd2; pulse_width = 8'd6;
        send(CMD_PROG, 8'h00, pack_ann_addr(2'd2, 4'd2, 4'd2, 6'd2));
        pulse_num = 8'd7; pulse_width = 8'd1;               // after accept
        wait_idle();
        check(n_prog == 2, $sformatf("%0d PROG pulses (latched 2, input changed to 7 after accept)", n_prog));
        check(width_err == 0 && act_cyc == 2 * 6,
              $sformatf("%0d PROG cycles = 2 x 6 (latched pulse_width, input changed to 1 after accept)", act_cyc));

        // C5: delayed op_done
        $fdisplay(fd, "\n--- op_done delayed by 10 cycles ---");
        op_delay = 10;
        clear_mon();
        exp_addr = pack_ann_addr(2'd0, 4'd3, 4'd3, 6'd3); exp_w = T_E;
        pulse_num = 8'd2; pulse_width = 8'(T_E);
        send(CMD_ERASE, 8'h00, pack_ann_addr(2'd0, 4'd3, 4'd3, 6'd3));
        begin
            int c0, c_sel, c_ack;
            c0 = cyc;
            wait (dut.pe_state == PE_PULSE); c_sel = cyc;
            wait (dut.pe_state == PE_WAIT_ACK); c_ack = cyc;
            wait (!busy);
            check(c_sel - c0 >= 10, $sformatf("no pulse before op_done (PE_SELECT held %0d cycles)", c_sel - c0));
            check(cyc - c_ack >= 10, $sformatf("idle only after op_done (PE_WAIT_ACK held %0d cycles)", cyc - c_ack));
        end
        wait_idle();
        check(n_erase == 2 && !op_timeout, "delayed op_done: 2 ERASE pulses, no error");
        op_delay = 0;

        // C6: op_done never
        $fdisplay(fd, "\n--- op_done never arrives ---");
        op_delay = -1;
        clear_mon();
        exp_addr = pack_ann_addr(2'd3, 4'd3, 4'd3, 6'd3);
        pulse_num = 8'd5; pulse_width = 8'(T_P); exp_w = T_P;
        send(CMD_PROG, 8'h00, pack_ann_addr(2'd3, 4'd3, 4'd3, 6'd3));
        wait_idle();
        check(op_timeout && n_prog == 0 && busy_cyc <= WDOG + 3,
              $sformatf("watchdog abort after %0d busy cycles, op_timeout = 1, no pulse", busy_cyc));
        op_delay = 0;
        clear_mon();
        pulse_num = 8'd1;
        send(CMD_PROG, 8'h00, pack_ann_addr(2'd3, 4'd3, 4'd3, 6'd3));
        wait_idle();
        check(!op_timeout && n_prog == 1, "next command clears op_timeout and runs normally");

        $fdisplay(fd, "\n// SUMMARY: %0d passed, %0d failed", n_pass, n_fail);
        $fdisplay(fd, "// RESULT: %s", (n_fail == 0) ? "PASS" : "FAIL");
        $fclose(fd);
        $display("controller_prog_erase_tb: %0d passed, %0d failed -> %s", n_pass, n_fail, REPORT_FILE);
        if (n_fail != 0) $fatal(1, "controller_prog_erase_tb failures");
        $finish;
    end

    initial begin
        #5ms;
        $fatal(1, "controller_prog_erase_tb: global timeout");
    end

endmodule
