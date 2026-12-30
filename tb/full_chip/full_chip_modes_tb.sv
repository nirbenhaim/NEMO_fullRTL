//------------------------------------------------------------------------------
// full_chip_modes_tb.sv
//------------------------------------------------------------------------------
// Whole-chip simulation, one mode per run, with self-checks and a saved
// waveform. The DUT is full_nemo_chip (tb/timing_doc/full_chip_models.sv):
//
//   nemo_top_wrapper: SPI receiver, parallel interface, input buffer,
//                     controller, output buffer                     - RTL
//   4 PEs x 4 chains of addr_tree_Nir_flow -> dsa -> act_sat         - RTL
//   full_yflash_array_model: Y-Flash cells, 16:1 column muxes, ADCs  - model
//   op_done (below)                                                   - model
//
// The analog side is a behavioral model: it answers the controller with the
// signals the analog core will drive (weight_read_data, the ADC codes and the
// op_done handshake). The test bench itself only drives the chip pads.
//
// Select the mode with +MODE=<name>:
//   prog        PROG  PE 1, SA 2, ROW 5, COL 7: 3 pulses of 5 cycles, cell 0 -> 3
//   erase       ERASE the same cell: 2 pulses of 2 cycles, cell 3 -> 1
//   read        READ  the same cell (weight 1): expected 1 (match), then
//               expected 2 (mismatch); both answers read back over MISO
//   inf         INF with weight set A (one 1 per output on word line o) and the
//               cell above = 1, pixel p = p: out[o] = o, out[71] = 37 + 71
//   inf_random  INF with pseudo-random sparse weights, PE 3 / SA 15 all 15
//               (forces ADC clipping) and pseudo-random 4-bit pixels
//
// Every check prints "CHECK PASS" or "CHECK FAIL"; the last line is
// "RESULT <mode> PASS|FAIL <passed>/<total>". "MARK <name> <time>" lines give
// the event times the run script uses for the wave-window zoom and cursors.
//------------------------------------------------------------------------------

`timescale 1ns/1ps

import ann_arch_pkg::*;
import parallel_interface_pkg::*;
import controller_pkg::*;

module full_chip_modes_tb;

    localparam time CLK_HALF  = 5ns;
    localparam time SCLK_HALF = 50ns;
    localparam int  D_SETUP   = 2;     // op_done in the 2nd PE_SELECT cycle
    localparam int  D_ACK     = 2;     // op_done in the 2nd PE_WAIT_ACK cycle
    localparam int  D_READ    = 4;     // op_done in the 4th READ cycle
    localparam int  PROBE_PE  = 1;     // probed tree: PE 1, ADC 0 (tree / wrapper channel 4)
    localparam int  PROBE_G   = 0;
    localparam int  PROBE_T   = PROBE_PE * ADCS_PER_SA + PROBE_G;
    localparam int  T_COL     = 18;    // INF: cycles per column position
    localparam int  N_INF     = NUM_COL_POS * T_COL;   // 288 INF cycles

    //--------------------------------------------------------------------------
    // Pads
    //--------------------------------------------------------------------------
    logic clk = 0, rst_n = 0, sclk = 0, mosi = 0, csn = 1, scan_en = 0;
    logic miso, irq, piso_out;
    logic op_done = 0;

    always #(CLK_HALF) clk = ~clk;

    full_nemo_chip dut (
        .clk(clk), .rst_n(rst_n),
        .sclk(sclk), .mosi(mosi), .csn(csn), .scan_en(scan_en),
        .miso(miso), .irq(irq), .piso_out(piso_out), .op_done(op_done)
    );

    `define W  dut.u_wrapper
    `define C  dut.u_wrapper.u_ann_controller
    `define A  dut.u_array

    //--------------------------------------------------------------------------
    // Analog side: op_done handshake (assumption, same as the timing docs).
    // A 1-cycle pulse in the D-th cycle of each wait: after the selectors are
    // set (PROG / ERASE), after the last pulse, and during READ.
    //--------------------------------------------------------------------------
    int wcnt = 0;
    always @(posedge clk) begin
        int d;
        d = 0;
        if (`C.pe_state == PE_SELECT   && `W.ctrl_busy) d = D_SETUP;
        if (`C.pe_state == PE_WAIT_ACK && `W.ctrl_busy) d = D_ACK;
        if (`C.rd_on)                                   d = D_READ;
        if (d != 0 && !op_done) begin
            op_done <= (wcnt + 1 == d - 1);
            wcnt    <= wcnt + 1;
        end else begin
            op_done <= 1'b0;
            wcnt    <= 0;
        end
    end

    //--------------------------------------------------------------------------
    // Signals for the waveform (decoded copies of DUT signals; logged with the
    // rest of the design)
    //--------------------------------------------------------------------------
    typedef enum logic [2:0] {
        P_HIZ = 3'b000, P_READ = 3'b001, P_PROG = 3'b010, P_ERASE = 3'b011, P_INF = 3'b100
    } pulse_mode_t;

    int              cyc = 0;                       // clk cycle number
    logic [8*12-1:0] phase_txt = "reset";           // test phase (radix ASCII)
    pulse_mode_t     pulses_mode;                   // pulses as a name
    int              sel_wl_bit, sel_bl_bit;        // lowest set bit, -1 if none
    int              sel_wl_count, sel_bl_count;    // number of set bits
    int              inf_col_pos;                   // INF: column position k from sel_COL_MUX
    int              inf_plane;                     // INF: bit-plane on sel_WL (7..0), -1 none
    logic [3:0]      cell_weight;                   // the PROG / ERASE / READ cell in the array model
    int              cell_idx;
    // packed arrays, so that "log -r" records them (unpacked arrays are memories)
    logic [NUM_SA-1:0][6:0]                adc_probe;   // ADC 0 of the 16 SAs of PE 1 = inputs of tree 4
    logic [NUM_TREES-1:0][10:0]            tree_sum;
    logic [NUM_TREES-1:0][ACC_WIDTH-1:0]   tree_acc;
    logic [NUM_TREES-1:0][ACT_WIDTH-1:0]   tree_act;
    logic [NUM_OUTPUTS-1:0][7:0]           out_buf;     // the wrapper's output buffer, one byte per output
    logic [7:0]      pix [INPUT_VECTOR_LEN];        // the pixels of the current INF

    function automatic int lsb_idx(input logic [NUM_WL-1:0] v);
        for (int i = 0; i < NUM_WL; i++) if (v[i]) return i;
        return -1;
    endfunction

    function automatic logic [NUM_WL-1:0] plane_vec(input int b);
        logic [NUM_WL-1:0] p;
        for (int k = 0; k < NUM_WL; k++) p[k] = pix[k][b];
        return p;
    endfunction

    function automatic int cidx(input int pe, input int sa, input int row, input int col);
        return (pe << 14) | (sa << 10) | (row << 6) | col;
    endfunction

    assign pulses_mode = pulse_mode_t'(`W.pulses);
    assign cell_weight = `A.yf[cell_idx];

    always_comb begin
        sel_wl_bit   = lsb_idx(`W.sel_WL);
        sel_bl_bit   = lsb_idx(`W.sel_BL);
        sel_wl_count = $countones(`W.sel_WL);
        sel_bl_count = $countones(`W.sel_BL);
        inf_col_pos  = ($countones(`W.sel_COL_MUX) == 1) ? lsb_idx(NUM_WL'(`W.sel_COL_MUX)) : -1;
        inf_plane    = -1;
        if (`W.sel_WL != '0)
            for (int b = 0; b < 8; b++) if (`W.sel_WL == plane_vec(b)) inf_plane = b;
        for (int s = 0; s < NUM_SA; s++)
            adc_probe[s] = dut.adc_codes[((PROBE_PE * NUM_SA + s) * ADCS_PER_SA + PROBE_G) * 7 +: 7];
        for (int t = 0; t < NUM_TREES; t++) begin
            tree_sum[t] = dut.tree_sum[t*11 +: 11];
            tree_acc[t] = dut.acc_out[t*ACC_WIDTH +: ACC_WIDTH];
            tree_act[t] = dut.act_out[t*ACT_WIDTH +: ACT_WIDTH];
        end
        for (int o = 0; o < NUM_OUTPUTS; o++) out_buf[o] = `W.result_reg[o*8 +: 8];
    end

    always @(posedge clk) cyc++;

    //--------------------------------------------------------------------------
    // Checks
    //--------------------------------------------------------------------------
    int n_pass = 0, n_fail = 0;
    string mode;

    task automatic check(input bit ok, input string msg);
        if (ok) begin n_pass++; $display("CHECK PASS  %s", msg); end
        else    begin n_fail++; $display("CHECK FAIL  %s", msg); end
    endtask

    task automatic mark(input string name);
        $display("MARK %s %0t", name, $time);
    endtask

    task automatic set_phase(input string s);
        phase_txt = '0;
        for (int i = 0; i < s.len() && i < 12; i++) phase_txt[(s.len() - 1 - i) * 8 +: 8] = s[i];
    endtask

    //--------------------------------------------------------------------------
    // Host SPI (mode 0, MSB first); MISO sampled on each sclk rise
    //--------------------------------------------------------------------------
    logic [WORD_WIDTH+2:0] miso_rx;

    task automatic spi_send(input logic [WORD_WIDTH-1:0] data, input logic [2:0] cmd);
        logic [WORD_WIDTH+2:0] frame;
        frame = {data, cmd};
        csn = 0;
        #(SCLK_HALF);
        for (int b = WORD_WIDTH + 2; b >= 0; b--) begin
            mosi = frame[b];
            #(SCLK_HALF); sclk = 1;
            miso_rx[b] = miso;
            #(SCLK_HALF); sclk = 0;
        end
        #(SCLK_HALF);
        csn  = 1;
        mosi = 0;
        #(4 * SCLK_HALF);
    endtask

    task automatic wait_idle();
        repeat (3) @(posedge clk);
        while (`W.ctrl_busy) @(posedge clk);
        repeat (12) @(posedge clk);
    endtask

    // the accept cycle of the last command (host_valid with a valid word)
    int  accept_cyc = -1;
    time accept_t;
    int  n_accept = 0;                      // accepted frames since reset
    always @(negedge clk) if (`W.ctrl_valid) begin accept_cyc = cyc; accept_t = $time; n_accept++; end

    //--------------------------------------------------------------------------
    // PROG / ERASE monitor: pulse train on `pulses`, selectors, clock edges
    //--------------------------------------------------------------------------
    logic [2:0] mon_mode = 3'b111;          // mode code being monitored
    int  p_start [$], p_len [$];            // pulse start cycles and lengths
    int  p_bad_sel = 0;                      // pulse cycles with wrong selectors
    int  p_aclk = 0;                         // analog_data_clk rises during pulses
    int  p_cycles = 0;
    logic [2:0] pulses_q = 3'b000;
    logic [NUM_WL-1:0] exp_wl;
    logic [NUM_BL-1:0] exp_bl;

    always @(negedge clk) begin
        #1;
        if (`W.pulses == mon_mode) begin
            if (pulses_q != mon_mode) begin p_start.push_back(cyc); p_len.push_back(0); end
            p_len[p_len.size() - 1]++;
            p_cycles++;
            if (`W.sel_WL != exp_wl || `W.sel_BL != exp_bl) p_bad_sel++;
        end
        pulses_q = `W.pulses;
    end
    always @(posedge dut.analog_data_clk) if (`W.pulses == mon_mode && mon_mode != P_INF) p_aclk++;

    task automatic run_pulse_cmd(input bit is_prog, input int n, input int width,
                                 input int w_before, input int w_after);
        ann_addr_t a;
        string nm;
        int gap_bad, len_bad, sel_set_cyc, rel_cyc, n_on;
        nm = is_prog ? "PROG" : "ERASE";
        a  = pack_ann_addr(2'd1, 4'd2, 4'd5, 6'd7);
        cell_idx = cidx(1, 2, 5, 7);
        `A.yf[cell_idx] = 4'(w_before);
        exp_wl = '0; exp_wl[2 * SA_ROWS + 5] = 1'b1;          // bit 37 = SA 2 * 16 + ROW 5
        exp_bl = '0; exp_bl[1 * SA_COLS + 7] = 1'b1;          // bit 71 = PE 1 * 64 + COL 7
        mon_mode = is_prog ? P_PROG : P_ERASE;
        p_start.delete(); p_len.delete(); p_bad_sel = 0; p_aclk = 0; p_cycles = 0;

        set_phase(is_prog ? "prog" : "erase");
        mark("frame_start");
        spi_send(build_host_pulse_word(PULSE_NUM_WIDTH'(n), PULSE_WIDTH_WIDTH'(width), a),
                 is_prog ? CMD_PROG : CMD_ERASE);
        wait_idle();
        $display("MARK accept %0t", accept_t);
        mark("idle");

        check(`W.host_pulse_num == n && `W.host_pulse_width == width,
              $sformatf("%s frame decoded: pulse_num = %0d, pulse_width = %0d", nm,
                        `W.host_pulse_num, `W.host_pulse_width));
        check(p_start.size() == n, $sformatf("%s: %0d pulses on `pulses` (expected %0d)", nm, p_start.size(), n));
        len_bad = 0; gap_bad = 0;
        foreach (p_len[i]) if (p_len[i] != width) len_bad++;
        for (int i = 1; i < p_start.size(); i++)
            if (p_start[i] - (p_start[i-1] + p_len[i-1]) != 1) gap_bad++;
        check(len_bad == 0, $sformatf("%s: every pulse is %0d cycles", nm, width));
        check(gap_bad == 0, $sformatf("%s: 1 HIZ cycle between pulses", nm));
        if (p_start.size() > 0)
            check(p_start[0] > accept_cyc, $sformatf("%s: first pulse at accept + %0d", nm, p_start[0] - accept_cyc));
        check(p_bad_sel == 0, $sformatf("%s: only sel_WL[37] and sel_BL[71] on during every pulse cycle", nm));
        check(p_aclk == p_cycles, $sformatf("%s: one analog_data_clk rise per pulse cycle (%0d of %0d)", nm, p_aclk, p_cycles));
        check(int'(cell_weight) == w_after,
              $sformatf("%s: array cell PE 1, SA 2, ROW 5, COL 7 went %0d -> %0d (expected %0d)", nm, w_before,
                        cell_weight, w_after));
        check(`W.sel_WL == '0 && `W.sel_BL == '0 && `W.pulses == P_HIZ && !`W.ctrl_busy,
              $sformatf("%s: back to idle, selectors released, mode HIZ", nm));
        check(!`W.ctrl_error, $sformatf("%s: no op_done timeout", nm));
        foreach (p_start[i]) $display("MARK pulse%0d %0t", i, accept_t + (p_start[i] - accept_cyc) * 2 * CLK_HALF);
    endtask

    //--------------------------------------------------------------------------
    // READ
    //--------------------------------------------------------------------------
    int rd_done_cnt = 0, rd_data_last = -1, rd_match_last = -1;
    always @(negedge clk) begin
        #1;
        if (`W.ctrl_read_done) rd_done_cnt++;
    end

    task automatic run_read(input int expected);
        ann_addr_t a;
        logic [WORD_WIDTH+2:0] rsp;
        a = pack_ann_addr(2'd1, 4'd2, 4'd5, 6'd7);
        rd_done_cnt = 0;
        mark($sformatf("read_exp%0d", expected));
        spi_send(build_host_ann_word(8'(expected), a), CMD_READ);
        wait_idle();
        $display("MARK read_accept_exp%0d %0t", expected, accept_t);
        check(rd_done_cnt == 1, $sformatf("READ exp %0d: read_done pulsed once", expected));
        check(`W.ctrl_read_data == cell_weight,
              $sformatf("READ exp %0d: read_data = %0d = cell weight", expected, `W.ctrl_read_data));
        check(`W.ctrl_read_match == (int'(cell_weight) == expected),
              $sformatf("READ exp %0d: read_match = %0d", expected, `W.ctrl_read_match));
        // the next frame (HIZ) returns {match, 7'h0, addr, data, error, busy, read_valid}
        mark($sformatf("read_rsp_exp%0d", expected));
        spi_send(build_host_ann_word(8'd0, '0), CMD_HIZ);
        rsp = miso_rx;
        check(rsp[34] == (int'(cell_weight) == expected) && rsp[26:11] == a && rsp[10:3] == 8'(cell_weight) && rsp[0],
              $sformatf("READ exp %0d: MISO answer match = %0d, addr = 0x%04h, data = %0d, read_valid = %0d",
                        expected, rsp[34], rsp[26:11], rsp[10:3], rsp[0]));
        wait_idle();
    endtask

    //--------------------------------------------------------------------------
    // INF
    //--------------------------------------------------------------------------
    int inf_on = -1;                    // first cycle with pulses = INF
    int n_inf = 0, n_start = 0, n_clear = 0, n_act = 0, sched_bad = 0, tv_bad = 0, av_bad = 0, irq_rise = 0;
    bit inf_mon = 0;
    logic start_q = 0, act_start_q = 0, irq_q = 0;

    always @(negedge clk) begin
        #1;
        if (inf_mon) begin
            if (`W.pulses == P_INF) begin
                if (inf_on < 0) inf_on = cyc;
                n_inf++;
            end
            if (inf_on >= 0 && cyc - inf_on < N_INF) begin
                int d, j, k, b;
                logic [NUM_BL-1:0] bl;
                d = cyc - inf_on; k = d / T_COL; j = d % T_COL;
                b = (j < 8) ? 7 - j : 7;
                // sel_BL / sel_COL_MUX move to the next column in boundary
                // cycle 16, 2 cycles before its b7 (not after the last column)
                if (j >= T_COL - 2 && k < NUM_COL_POS - 1) k++;
                bl = '0;
                for (int i = k; i < NUM_BL; i += NUM_COL_POS) bl[i] = 1'b1;
                if (`W.pulses != P_INF || `W.sel_WL != plane_vec(b) || `W.sel_BL != bl ||
                    `W.sel_COL_MUX != NUM_COL_POS'(1) << k) sched_bad++;
            end
            n_start += `W.start;
            n_clear += `W.dsa_clear;
            n_act   += `W.act_start;
            if (dut.tree_result_valid != {NUM_TREES{start_q}})  tv_bad++;
            if (dut.act_valid != {NUM_TREES{act_start_q}})      av_bad++;
            if (irq && !irq_q) irq_rise++;
        end
        start_q = `W.start; act_start_q = `W.act_start; irq_q = irq;
    end

    // independent reference of one output (array model + tree + DSA + act_sat)
    function automatic int ref_out(input int pe, input int col);
        int acc, sum, p;
        acc = 0;
        for (int b = 7; b >= 0; b--) begin
            sum = 0;
            for (int sa = 0; sa < NUM_SA; sa++) begin
                p = 0;
                for (int r = 0; r < SA_ROWS; r++)
                    if (pix[sa * SA_ROWS + r][b]) p += int'(`A.yf[cidx(pe, sa, r, col)]);
                sum += (p > 127) ? 127 : p;
            end
            acc = ((acc << 1) + sum) & ((1 << ACC_WIDTH) - 1);
        end
        return (acc >= 256) ? 255 : acc;
    endfunction

    task automatic load_set_A();
        for (int i = 0; i < TOTAL_WEIGHT_LOCATIONS; i++) `A.yf[i] = '0;
        for (int pe = 0; pe < NUM_PE; pe++)
            for (int col = 0; col < SA_COLS; col++) begin
                int o;
                o = pe * SA_COLS + col;                       // output index = word line
                `A.yf[cidx(pe, o / SA_ROWS, o % SA_ROWS, col)] = 4'd1;
            end
        `A.yf[cidx(1, 2, 5, 7)] = 4'd1;                        // the PROG / ERASE cell, adds pixel 37 to output 71
        for (int p = 0; p < INPUT_VECTOR_LEN; p++) pix[p] = 8'(p);
    endtask

    task automatic load_set_B();                             // same data as INF 2 of the full-RTL doc
        int unsigned s;
        s = 32'h1234_5678;
        for (int i = 0; i < TOTAL_WEIGHT_LOCATIONS; i++) begin
            s = s * 1664525 + 1013904223;
            `A.yf[i] = ((s >> 24) % 64 == 0) ? 4'(1 + (s >> 8) % 15) : 4'd0;
        end
        for (int r = 0; r < SA_ROWS; r++)
            for (int c = 0; c < SA_COLS; c++) `A.yf[cidx(3, 15, r, c)] = 4'd15;
        for (int p = 0; p < INPUT_VECTOR_LEN; p++) begin
            s = s * 1664525 + 1013904223;
            pix[p] = 8'((s >> 16) % 16);
        end
    endtask

    task automatic run_inf();
        int exp_out [NUM_OUTPUTS];
        int buf_bad, spi_bad, n_sat, n_zero, clip0, acc0;
        logic [OUTPUT_BITS-1:0] rd_result;

        cell_idx = cidx(1, 2, 5, 7);
        for (int o = 0; o < NUM_OUTPUTS; o++) exp_out[o] = ref_out(o / SA_COLS, o % SA_COLS);
        clip0 = `A.adc_clip_cnt;

        acc0 = n_accept;
        set_phase("inf_load");
        mark("inf_start_frame");
        spi_send(build_host_ann_word(8'h00, '0), CMD_INF);
        for (int p = 0; p < INPUT_VECTOR_LEN; p++) begin
            if (p == INPUT_VECTOR_LEN - 1) begin inf_mon = 1; mark("pixel255_frame"); end
            spi_send(build_host_ann_word(pix[p], '0), CMD_INF);
            if (p == 0) $display("MARK pixel0_accept %0t", accept_t);
        end
        set_phase("inf_compute");
        wait_idle();
        repeat (10) @(posedge clk);
        inf_mon = 0;
        $display("MARK last_pixel_accept %0t", accept_t);

        check(n_accept - acc0 == INPUT_VECTOR_LEN + 1,
              $sformatf("INF: %0d frames accepted (start frame + 256 pixels)", n_accept - acc0));
        check(n_inf == N_INF, $sformatf("INF: pulses = INF for %0d cycles without a gap (expected %0d)", n_inf, N_INF));
        check(sched_bad == 0,
              $sformatf("INF: every INF cycle has the right bit-plane on sel_WL, column on sel_BL and sel_COL_MUX (%0d differ)", sched_bad));
        check(n_start == 128 && n_clear == 16 && n_act == 16,
              $sformatf("INF: strobes start = %0d, dsa_clear = %0d, act_start = %0d (expected 128, 16, 16)", n_start, n_clear, n_act));
        check(tv_bad == 0, "INF: all 16 trees: out_valid one cycle after start");
        check(av_bad == 0, "INF: all 16 chains: act_valid one cycle after act_start");
        check(`W.cols_captured == NUM_COL_POS && `W.result_valid,
              $sformatf("INF: output buffer holds %0d columns, result_valid = %0d", `W.cols_captured, `W.result_valid));
        check(irq_rise == 1 && irq, "INF: irq rose once at the end");
        buf_bad = 0; n_sat = 0; n_zero = 0;
        for (int o = 0; o < NUM_OUTPUTS; o++) begin
            if (out_buf[o] != exp_out[o]) begin
                if (buf_bad < 5) $display("      out[%0d] = %0d, reference %0d", o, out_buf[o], exp_out[o]);
                buf_bad++;
            end
            n_sat  += (exp_out[o] == 255);
            n_zero += (exp_out[o] == 0);
        end
        check(buf_bad == 0, $sformatf("INF: all 256 outputs = reference (%0d differ; %0d at 255, %0d at 0; %0d ADC codes clipped)",
                                      buf_bad, n_sat, n_zero, `A.adc_clip_cnt - clip0));
        $write("INFO out[64..79] =");
        for (int o = 64; o < 80; o++) $write(" %0d", out_buf[o]);
        $display("");

        // read the 256 results back over SPI: frame i selects word i, frame i+1 returns it
        set_phase("readback");
        mark("readback");
        spi_send(build_host_ann_word(8'd0, '0), CMD_HIZ);
        for (int k = 0; k < OUTPUT_BITS / WORD_WIDTH; k++) begin
            spi_send(build_host_ann_word(8'((k + 1) % (OUTPUT_BITS / WORD_WIDTH)), '0), CMD_HIZ);
            rd_result[k*WORD_WIDTH +: WORD_WIDTH] = miso_rx[WORD_WIDTH+2:3];
        end
        spi_bad = 0;
        for (int o = 0; o < NUM_OUTPUTS; o++) spi_bad += (rd_result[o*8 +: 8] != out_buf[o]);
        check(spi_bad == 0, $sformatf("INF: 256 results read over MISO (65 frames) = output buffer (%0d differ)", spi_bad));
        mark("readback_done");
    endtask

    //--------------------------------------------------------------------------
    // Scenario
    //--------------------------------------------------------------------------
    initial begin
        if (!$value$plusargs("MODE=%s", mode)) mode = "prog";
        $display("MODE %s", mode);
        cell_idx = cidx(1, 2, 5, 7);
        for (int p = 0; p < INPUT_VECTOR_LEN; p++) pix[p] = 8'(p);
        repeat (5) @(posedge clk);
        rst_n = 1;
        repeat (10) @(posedge clk);
        mark("reset_done");

        case (mode)
            "prog":       run_pulse_cmd(1, 3, 5, 0, 3);
            "erase":      run_pulse_cmd(0, 2, 2, 3, 1);
            "read": begin
                set_phase("read");
                `A.yf[cell_idx] = 4'd1;
                run_read(1);
                run_read(2);
            end
            "inf":        begin load_set_A(); run_inf(); end
            "inf_random": begin load_set_B(); run_inf(); end
            default: $fatal(1, "unknown +MODE=%s (prog, erase, read, inf, inf_random)", mode);
        endcase

        set_phase("done");
        repeat (20) @(posedge clk);
        $display("RESULT %s %s %0d/%0d", mode, (n_fail == 0) ? "PASS" : "FAIL", n_pass, n_pass + n_fail);
        $finish;
    end

    // watchdog
    initial begin
        #10ms;
        $display("RESULT %s FAIL timeout", mode);
        $finish;
    end

endmodule
