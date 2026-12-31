//------------------------------------------------------------------------------
// full_chip_modes_tb.sv
//------------------------------------------------------------------------------
// Whole-chip simulation, one test per run, with self-checks and a saved
// waveform. The DUT is full_nemo_chip (tb/timing_doc/full_chip_models.sv):
//
//   nemo_top_wrapper: SPI receiver, parallel interface, input buffer,
//                     controller, output buffer, PISO                - RTL
//   4 PEs x 4 chains of addr_tree_Nir_flow -> dsa -> act_sat         - RTL
//   full_yflash_array_model: Y-Flash cells, 16:1 column muxes, ADCs  - model
//   op_done (below)                                                   - model
//
// The analog side is a behavioral model: it answers the controller with the
// signals the analog core will drive (weight_read_data, the ADC codes and the
// op_done handshake). The test bench itself drives only the chip pads.
//
// Select the test with +MODE=<name> (list in tb/full_chip/README.md), and the
// seed of the random test with +SEED=<n>.
//
// Output lines (parsed by run_modes.py):
//   SECTION <mode> | <step>
//   CHECK PASS|FAIL [<mode> | <step>] <what was checked, with values>
//   MARK <name> <time>          event times for the wave cursors
//   ZOOM <from> <to>            wave window for the layout
//   RESULT <mode> PASS|FAIL <passed>/<total>
//------------------------------------------------------------------------------

`timescale 1ns/1ps

import ann_arch_pkg::*;
import parallel_interface_pkg::*;
import controller_pkg::*;

module full_chip_modes_tb;

    localparam time CLK_HALF  = 5ns;
    localparam time T_CLK     = 2 * CLK_HALF;
    localparam time SCLK_HALF = 50ns;
    localparam int  D_SETUP   = 2;     // op_done in the 2nd PE_SELECT cycle
    localparam int  D_ACK     = 2;     // op_done in the 2nd PE_WAIT_ACK cycle
    localparam int  D_READ    = 4;     // op_done in the 4th READ cycle
    localparam int  PROBE_PE  = 1;     // probed tree: PE 1, ADC 0 (tree / wrapper channel 4)
    localparam int  PROBE_G   = 0;
    localparam int  T_COL     = 8;     // INF: cycles per column position (back to back)
    localparam int  N_INF     = NUM_COL_POS * T_COL + 1;   // 129 INF cycles: 128 conversions
                                                         // + the tree sample of the last one
    localparam int  OP_DONE_TIMEOUT_CYC = DEFAULT_OP_DONE_TIMEOUT;   // controller watchdogs (defaults)
    localparam int  COLLECT_TIMEOUT_CYC = DEFAULT_COLLECT_TIMEOUT;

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
    //   OD_NORMAL     1-cycle pulse in the D-th cycle of each wait: set-up
    //                 after the selectors (PROG / ERASE), ack after the last
    //                 pulse, and during READ
    //   OD_NEVER      op_done never comes (watchdog tests)
    //   OD_SETUP_ONLY only the set-up answer, no ack and no READ answer
    //   OD_HIGH       op_done stuck high (open question O1)
    //--------------------------------------------------------------------------
    typedef enum logic [1:0] {OD_NORMAL, OD_NEVER, OD_SETUP_ONLY, OD_HIGH} od_mode_t;
    od_mode_t od_mode = OD_NORMAL;
    int wcnt = 0;
    always @(posedge clk) begin
        int d;
        d = 0;
        if (od_mode == OD_HIGH) begin
            op_done <= 1'b1; wcnt <= 0;
        end else if (od_mode == OD_NEVER) begin
            op_done <= 1'b0; wcnt <= 0;
        end else begin
            if (`C.pe_state == PE_SELECT && `W.ctrl_busy) d = D_SETUP;
            if (od_mode == OD_NORMAL) begin
                if (`C.pe_state == PE_WAIT_ACK && `W.ctrl_busy) d = D_ACK;
                if (`C.rd_on)                                   d = D_READ;
            end
            if (d != 0 && !op_done) begin
                op_done <= (wcnt + 1 == d - 1);
                wcnt    <= wcnt + 1;
            end else begin
                op_done <= 1'b0;
                wcnt    <= 0;
            end
        end
    end

    //--------------------------------------------------------------------------
    // Signals for the waveform (decoded copies of DUT signals)
    //--------------------------------------------------------------------------
    typedef enum logic [2:0] {
        P_HIZ = 3'b000, P_READ = 3'b001, P_PROG = 3'b010, P_ERASE = 3'b011, P_INF = 3'b100
    } pulse_mode_t;

    int              cyc = 0;                       // clk cycle number
    logic [8*48-1:0] test_txt = "reset";            // current test step (radix ASCII)
    pulse_mode_t     pulses_mode;                   // pulses as a name
    int              sel_wl_bit, sel_bl_bit;        // lowest set bit, -1 if none
    int              sel_wl_count, sel_bl_count;    // number of set bits
    int              inf_col_pos;                   // INF: column position k from sel_COL_MUX
    int              inf_plane;                     // INF: bit-plane on sel_WL (7..0), -1 none
    logic [3:0]      cell_weight;                   // the cell of the current PROG / ERASE / READ
    int              cell_idx;
    // packed arrays, so that "log -r" records them (unpacked arrays are memories)
    logic [NUM_SA-1:0][6:0]                adc_probe;   // ADC 0 of the 16 SAs of PE 1 = inputs of tree 4
    logic [NUM_TREES-1:0][10:0]            tree_sum;
    logic [NUM_TREES-1:0][ACC_WIDTH-1:0]   tree_acc;
    logic [NUM_TREES-1:0][ACT_WIDTH-1:0]   tree_act;
    logic [NUM_OUTPUTS-1:0][7:0]           out_buf;     // the wrapper's output buffer, one byte per output
    logic [OUTPUT_BITS-1:0]                piso_cap;    // bits seen on piso_out, shifted in MSB first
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
    // Reporting
    //--------------------------------------------------------------------------
    int    n_pass = 0, n_fail = 0;
    string mode, sect = "start";

    task automatic section(input string s);
        sect = s;
        test_txt = '0;
        for (int i = 0; i < s.len() && i < 48; i++) test_txt[(((s.len() < 48) ? s.len() : 48) - 1 - i) * 8 +: 8] = s[i];
        $display("SECTION %s | %s", mode, s);
    endtask

    task automatic check(input bit ok, input string msg);
        if (ok) n_pass++; else n_fail++;
        $display("CHECK %s [%s | %s] %s", ok ? "PASS" : "FAIL", mode, sect, msg);
    endtask

    task automatic mark(input string name);
        $display("MARK %s %0t", name, $time);
    endtask

    bit zoom_set = 0;
    task automatic zoom(input time a, input time b);   // first call wins
        if (!zoom_set) $display("ZOOM %0t %0t", a, b);
        zoom_set = 1;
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

    // wait until the controller is idle (or max cycles), then 12 more cycles
    task automatic wait_idle(input int max_cyc = 200000);
        int n;
        n = 0;
        repeat (3) @(posedge clk);
        while (`W.ctrl_busy && n < max_cyc) begin @(posedge clk); n++; end
        repeat (12) @(posedge clk);
    endtask

    task automatic reset_chip(input int n);
        @(negedge clk);
        rst_n = 0;
        mark("reset_low");
        repeat (n) @(posedge clk);
        @(negedge clk);
        rst_n = 1;
        mark("reset_high");
        repeat (5) @(posedge clk);
    endtask

    //--------------------------------------------------------------------------
    // Activity monitor (sampled in the middle of each cycle)
    //--------------------------------------------------------------------------
    int  accept_cyc = -1;
    time accept_t;
    int  n_accept = 0, n_host_valid = 0, n_read_done = 0, n_not_idle = 0, n_sel_on = 0;
    int  n_mode_cyc [8];
    int  busy_at_frame [$];                 // ctrl_busy at each received frame (host_valid)
    int  idle_cyc = -1;                      // first cycle back in S_IDLE after busy

    task automatic clear_activity();
        n_accept = 0; n_host_valid = 0; n_read_done = 0; n_not_idle = 0; n_sel_on = 0;
        foreach (n_mode_cyc[i]) n_mode_cyc[i] = 0;
        busy_at_frame.delete();
    endtask

    logic busy_q = 0;
    always @(negedge clk) begin
        #1;
        if (`W.ctrl_valid) begin accept_cyc = cyc; accept_t = $time; n_accept++; end
        if (`W.host_valid) begin n_host_valid++; busy_at_frame.push_back(`W.ctrl_busy); end
        if (`W.ctrl_read_done) n_read_done++;
        if (`C.state != S_IDLE) n_not_idle++;
        if (`W.sel_WL != '0 || `W.sel_BL != '0) n_sel_on++;
        n_mode_cyc[`W.pulses]++;
        if (busy_q && !`W.ctrl_busy) idle_cyc = cyc;
        busy_q = `W.ctrl_busy;
    end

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

    // select the cell of the next PROG / ERASE / READ
    ann_addr_t cell_addr;
    int c_pe, c_sa, c_row, c_col;
    task automatic set_cell(input int pe, input int sa, input int row, input int col);
        c_pe = pe; c_sa = sa; c_row = row; c_col = col;
        cell_addr = pack_ann_addr(2'(pe), 4'(sa), 4'(row), 6'(col));
        cell_idx  = cidx(pe, sa, row, col);
        exp_wl = '0; exp_wl[sa * SA_ROWS + row] = 1'b1;
        exp_bl = '0; exp_bl[pe * SA_COLS + col] = 1'b1;
    endtask

    function automatic string cell_name();
        return $sformatf("PE %0d, SA %0d, ROW %0d, COL %0d", c_pe, c_sa, c_row, c_col);
    endfunction

    task automatic start_pulse_monitor(input bit is_prog);
        mon_mode = is_prog ? P_PROG : P_ERASE;
        p_start.delete(); p_len.delete(); p_bad_sel = 0; p_aclk = 0; p_cycles = 0;
    endtask

    // PROG or ERASE of the current cell, with all checks
    task automatic do_pulse_cmd(input bit is_prog, input int n, input int width,
                                input int w_before, input int w_after);
        string nm;
        int gap_bad, len_bad;
        nm = is_prog ? "PROG" : "ERASE";
        `A.yf[cell_idx] = 4'(w_before);
        start_pulse_monitor(is_prog);
        clear_activity();
        spi_send(build_host_pulse_word(PULSE_NUM_WIDTH'(n), PULSE_WIDTH_WIDTH'(width), cell_addr),
                 is_prog ? CMD_PROG : CMD_ERASE);
        wait_idle();
        $display("MARK %s_accept %0t", nm, accept_t);
        foreach (p_start[i]) $display("MARK pulse%0d %0t", i, accept_t + (p_start[i] - accept_cyc) * T_CLK);
        zoom(accept_t - 100ns, accept_t + (idle_cyc - accept_cyc + 6) * T_CLK);

        check(`W.host_pulse_num == n && `W.host_pulse_width == width,
              $sformatf("frame decoded: pulse_num = %0d, pulse_width = %0d", `W.host_pulse_num, `W.host_pulse_width));
        check(p_start.size() == n, $sformatf("%0d pulses on `pulses` (expected %0d)", p_start.size(), n));
        len_bad = 0; gap_bad = 0;
        foreach (p_len[i]) if (p_len[i] != width) len_bad++;
        for (int i = 1; i < p_start.size(); i++)
            if (p_start[i] - (p_start[i-1] + p_len[i-1]) != 1) gap_bad++;
        check(len_bad == 0, $sformatf("every pulse is %0d cycles (%0d differ)", width, len_bad));
        check(gap_bad == 0, $sformatf("1 HIZ cycle between pulses (%0d gaps differ)", gap_bad));
        if (p_start.size() > 0)
            check(p_start[0] > accept_cyc, $sformatf("first pulse at accept + %0d cycles", p_start[0] - accept_cyc));
        check(p_bad_sel == 0, $sformatf("only sel_WL[%0d] and sel_BL[%0d] on during every pulse cycle",
                                        c_sa * SA_ROWS + c_row, c_pe * SA_COLS + c_col));
        check(p_aclk == p_cycles, $sformatf("one analog_data_clk rise per pulse cycle (%0d of %0d)", p_aclk, p_cycles));
        check(int'(cell_weight) == w_after,
              $sformatf("cell %s went %0d -> %0d (expected %0d)", cell_name(), w_before, cell_weight, w_after));
        check(`W.sel_WL == '0 && `W.sel_BL == '0 && `W.pulses == P_HIZ && !`W.ctrl_busy,
              "back to idle, selectors released, mode HIZ");
        check(!`W.ctrl_error, "no op_done timeout");
    endtask

    // READ of the current cell with all checks; the answer is read over MISO
    task automatic do_read(input int expected);
        logic [WORD_WIDTH+2:0] rsp;
        bit m;
        clear_activity();
        spi_send(build_host_ann_word(8'(expected), cell_addr), CMD_READ);
        wait_idle();
        $display("MARK READ_accept_exp%0d %0t", expected, accept_t);
        zoom(accept_t - 100ns, accept_t + 150ns);
        m = (int'(cell_weight) == expected);
        check(n_read_done == 1, $sformatf("read_done pulsed %0d time(s) (expected 1)", n_read_done));
        check(n_mode_cyc[P_READ] >= 1, $sformatf("mode READ on the pins for %0d cycles", n_mode_cyc[P_READ]));
        check(`W.ctrl_read_data == cell_weight,
              $sformatf("read_data = %0d = weight of cell %s", `W.ctrl_read_data, cell_name()));
        check(`W.ctrl_read_match == m, $sformatf("read_match = %0d (expected weight %0d)", `W.ctrl_read_match, expected));
        // the next frame (HIZ) returns {match, 7'h0, addr, data, error, busy, read_valid}
        spi_send(build_host_ann_word(8'd0, '0), CMD_HIZ);
        rsp = miso_rx;
        check(rsp[34] == m && rsp[26:11] == cell_addr && rsp[10:3] == 8'(cell_weight) && rsp[0],
              $sformatf("MISO answer: match = %0d, addr = 0x%04h, data = %0d, read_valid = %0d",
                        rsp[34], rsp[26:11], rsp[10:3], rsp[0]));
        wait_idle();
    endtask

    //--------------------------------------------------------------------------
    // INF monitor
    //--------------------------------------------------------------------------
    int inf_on = -1;                    // first cycle with pulses = INF
    int n_inf = 0, n_start = 0, n_clear = 0, n_act = 0, n_act_clr = 0, sched_bad = 0, tv_bad = 0, tv_bad_neg = 0, av_bad = 0, irq_rise = 0;
    int piso_n = 0;
    bit inf_mon = 0, rv_dropped = 0, inf_started = 0;
    time piso_t0 = 0;
    logic start_q = 0, act_start_q = 0, irq_q = 0;

    task automatic inf_monitor_reset();
        inf_on = -1; n_inf = 0; n_start = 0; n_clear = 0; n_act = 0; n_act_clr = 0; sched_bad = 0; tv_bad = 0; tv_bad_neg = 0; av_bad = 0;
        irq_rise = 0; piso_n = 0; rv_dropped = 0; inf_started = 0; piso_t0 = 0;
    endtask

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
                b = 7 - j;
                // each column is held exactly 8 cycles; the last INF cycle
                // (tree sample of b0 of column 15) still shows column 15 and
                // the next plane selected after b0 (b7)
                if (k >= NUM_COL_POS) begin k = NUM_COL_POS - 1; b = 7; end
                bl = '0;
                for (int i = k; i < NUM_BL; i += NUM_COL_POS) bl[i] = 1'b1;
                if (`W.pulses != P_INF || `W.sel_WL != plane_vec(b) || `W.sel_BL != bl ||
                    `W.sel_COL_MUX != NUM_COL_POS'(1) << k) sched_bad++;
            end
            n_start += `W.start;
            n_clear += `W.dsa_clear;
            n_act   += `W.act_start;
            n_act_clr += `W.act_start && `W.dsa_clear;   // act_sat takes column k while the DSA loads k+1
            if (dut.tree_result_valid != {NUM_TREES{start_q}})  tv_bad++;      // posedge capture: 1 cycle
            if (dut.tree_result_valid != {NUM_TREES{`W.start}}) tv_bad_neg++;  // negedge capture: half a cycle
            if (dut.act_valid != {NUM_TREES{act_start_q}})      av_bad++;
            if (irq && !irq_q) irq_rise++;
            if (`W.ctrl_inf_start) inf_started = 1;
            if (inf_started && !`W.result_valid) rv_dropped = 1;
        end
        if (`W.piso_running) begin
            if (piso_n == 0) piso_t0 = $time;
            piso_cap = {piso_cap[OUTPUT_BITS-2:0], piso_out};
            piso_n++;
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

    //--------------------------------------------------------------------------
    // Data sets (loaded into the array model by backdoor)
    //--------------------------------------------------------------------------
    function automatic int unsigned lcg(inout int unsigned s);
        s = s * 1664525 + 1013904223;
        return s;
    endfunction

    // set A: for output o = PE*64 + COL one cell of weight 1 on word line o;
    // the cell PE 1, SA 2, ROW 5, COL 7 = 1 (adds pixel 37 to output 71),
    // or left as it is when keep_cell = 1; pixel p = p
    task automatic load_set_A(input bit keep_cell = 0);
        logic [3:0] keep;
        keep = `A.yf[cidx(1, 2, 5, 7)];
        for (int i = 0; i < TOTAL_WEIGHT_LOCATIONS; i++) `A.yf[i] = '0;
        for (int pe = 0; pe < NUM_PE; pe++)
            for (int col = 0; col < SA_COLS; col++) begin
                int o;
                o = pe * SA_COLS + col;
                `A.yf[cidx(pe, o / SA_ROWS, o % SA_ROWS, col)] = 4'd1;
            end
        `A.yf[cidx(1, 2, 5, 7)] = keep_cell ? keep : 4'd1;
        for (int p = 0; p < INPUT_VECTOR_LEN; p++) pix[p] = 8'(p);
    endtask

    // set B: same data as INF 2 of the full-RTL doc
    task automatic load_set_B();
        int unsigned s;
        s = 32'h1234_5678;
        for (int i = 0; i < TOTAL_WEIGHT_LOCATIONS; i++) begin
            void'(lcg(s));
            `A.yf[i] = ((s >> 24) % 64 == 0) ? 4'(1 + (s >> 8) % 15) : 4'd0;
        end
        for (int r = 0; r < SA_ROWS; r++)
            for (int c = 0; c < SA_COLS; c++) `A.yf[cidx(3, 15, r, c)] = 4'd15;
        for (int p = 0; p < INPUT_VECTOR_LEN; p++) begin
            void'(lcg(s));
            pix[p] = 8'((s >> 16) % 16);
        end
    endtask

    task automatic load_uniform(input int w, input int px);
        for (int i = 0; i < TOTAL_WEIGHT_LOCATIONS; i++) `A.yf[i] = 4'(w);
        for (int p = 0; p < INPUT_VECTOR_LEN; p++) pix[p] = 8'(px);
    endtask

    // random set: a cell is non-zero with probability 1/density, value 1..wmax;
    // pixels 0..pmax
    task automatic load_random(input int unsigned seed, input int density, input int wmax, input int pmax);
        int unsigned s;
        s = seed;
        for (int i = 0; i < TOTAL_WEIGHT_LOCATIONS; i++) begin
            void'(lcg(s));
            `A.yf[i] = ((s >> 20) % density == 0) ? 4'(1 + (s >> 8) % wmax) : 4'd0;
        end
        for (int p = 0; p < INPUT_VECTOR_LEN; p++) begin
            void'(lcg(s));
            pix[p] = 8'((s >> 16) % (pmax + 1));
        end
    endtask

    //--------------------------------------------------------------------------
    // INF
    //--------------------------------------------------------------------------
    task automatic inf_send_pixels(input int n_pix = INPUT_VECTOR_LEN);
        spi_send(build_host_ann_word(8'h00, '0), CMD_INF);
        for (int p = 0; p < n_pix; p++) begin
            if (p == INPUT_VECTOR_LEN - 1) begin inf_mon = 1; mark("pixel255_frame"); end
            spi_send(build_host_ann_word(pix[p], '0), CMD_INF);
        end
    endtask

    // INF of the loaded data with all checks, then the SPI readback.
    // n_sat / n_zero: outputs at 255 / 0 in the reference
    int last_n_sat = 0, last_n_zero = 0;
    task automatic run_inf(input bit zoom_on_piso = 0);
        int exp_out [NUM_OUTPUTS];
        int buf_bad, spi_bad, clip0, conv0, acc0;
        logic [OUTPUT_BITS-1:0] rd_result;

        for (int o = 0; o < NUM_OUTPUTS; o++) exp_out[o] = ref_out(o / SA_COLS, o % SA_COLS);
        clip0 = `A.adc_clip_cnt; conv0 = `A.adc_conv_cnt;
        inf_monitor_reset();
        acc0 = n_accept;

        inf_send_pixels();
        wait_idle();
        repeat (10) @(posedge clk);
        $display("MARK last_pixel_accept %0t", accept_t);
        if (!zoom_on_piso) zoom(accept_t - 100ns, accept_t + 1500ns);

        check(n_accept - acc0 == INPUT_VECTOR_LEN + 1,
              $sformatf("%0d frames accepted (start frame + 256 pixels)", n_accept - acc0));
        check(n_inf == N_INF, $sformatf("pulses = INF for %0d cycles without a gap (expected %0d)", n_inf, N_INF));
        check(sched_bad == 0,
              $sformatf("every INF cycle: right bit-plane on sel_WL, column on sel_BL and sel_COL_MUX (%0d differ)", sched_bad));
        check(n_start == 128 && n_clear == 16 && n_act == 16,
              $sformatf("strobes start = %0d, dsa_clear = %0d, act_start = %0d (expected 128, 16, 16)", n_start, n_clear, n_act));
        check(n_act_clr == NUM_COL_POS - 1,
              $sformatf("columns overlap: %0d of 15 act_start in the same cycle as the next column's dsa_clear (DSA load)", n_act_clr));
        check(tv_bad == 0 || tv_bad_neg == 0, (tv_bad == 0) ?
              "all 16 trees: out_valid one cycle after start (tree captures on the rising edge)" :
              "all 16 trees: out_valid half a cycle after start (tree captures on the falling edge)");
        check(av_bad == 0, "all 16 chains: act_valid one cycle after act_start");
        check(`W.cols_captured == NUM_COL_POS && `W.result_valid,
              $sformatf("output buffer holds %0d columns, result_valid = %0d", `W.cols_captured, `W.result_valid));
        check(irq_rise == 1 && irq, "irq rose once at the end");
        buf_bad = 0; last_n_sat = 0; last_n_zero = 0;
        for (int o = 0; o < NUM_OUTPUTS; o++) begin
            if (out_buf[o] != exp_out[o]) begin
                if (buf_bad < 5) $display("      out[%0d] = %0d, reference %0d", o, out_buf[o], exp_out[o]);
                buf_bad++;
            end
            last_n_sat  += (exp_out[o] == 255);
            last_n_zero += (exp_out[o] == 0);
        end
        check(buf_bad == 0,
              $sformatf("all 256 outputs = reference (%0d differ; %0d at 255, %0d at 0; %0d of %0d ADC codes clipped)",
                        buf_bad, last_n_sat, last_n_zero, `A.adc_clip_cnt - clip0, `A.adc_conv_cnt - conv0));
        $write("INFO [%s | %s] out[64..79] =", mode, sect);
        for (int o = 64; o < 80; o++) $write(" %0d", out_buf[o]);
        $display("");

        // read the 256 results back over SPI: frame i selects word i, frame i+1 returns it
        mark("readback");
        spi_send(build_host_ann_word(8'd0, '0), CMD_HIZ);
        for (int k = 0; k < OUTPUT_BITS / WORD_WIDTH; k++) begin
            spi_send(build_host_ann_word(8'((k + 1) % (OUTPUT_BITS / WORD_WIDTH)), '0), CMD_HIZ);
            rd_result[k*WORD_WIDTH +: WORD_WIDTH] = miso_rx[WORD_WIDTH+2:3];
        end
        spi_bad = 0;
        for (int o = 0; o < NUM_OUTPUTS; o++) spi_bad += (rd_result[o*8 +: 8] != out_buf[o]);
        check(spi_bad == 0, $sformatf("256 results read over MISO (65 frames) = output buffer (%0d differ)", spi_bad));
        check(piso_n == OUTPUT_BITS && piso_cap == `W.result_reg,
              $sformatf("PISO: %0d bits on piso_out after irq = output buffer, byte 255 bit 7 first", piso_n));
        $display("MARK piso_start %0t", piso_t0);
        if (zoom_on_piso) zoom(piso_t0 - 200ns, piso_t0 + 1000ns);
        mark("readback_done");
        inf_mon = 0;
    endtask

    //==========================================================================
    // Tests
    //==========================================================================

    task automatic t_prog();
        set_cell(1, 2, 5, 7);
        section("PROG 3 pulses x 5 cycles, cell 0 -> 3");
        do_pulse_cmd(1, 3, 5, 0, 3);
    endtask

    task automatic t_erase();
        set_cell(1, 2, 5, 7);
        section("ERASE 2 pulses x 2 cycles, cell 3 -> 1");
        do_pulse_cmd(0, 2, 2, 3, 1);
    endtask

    task automatic t_read();
        set_cell(1, 2, 5, 7);
        `A.yf[cell_idx] = 4'd1;
        section("READ cell = 1, expected 1 (match)");
        do_read(1);
        section("READ cell = 1, expected 2 (mismatch)");
        do_read(2);
    endtask

    task automatic t_inf();
        set_cell(1, 2, 5, 7);
        section("INF set A, pixel p = p");
        load_set_A();
        run_inf();
        check(out_buf[71] == 108, $sformatf("output 71 = %0d (71 + pixel 37 = 108)", out_buf[71]));
    endtask

    task automatic t_inf_random();
        section("INF set B: random weights and 4-bit pixels");
        load_set_B();
        run_inf();
    endtask

    task automatic t_piso();
        section("INF set B, PISO stream of the result");
        load_set_B();
        run_inf(1);
    endtask

    // 1. op_done never comes
    task automatic t_timeout_op_done();
        int t0;
        set_cell(1, 2, 5, 7);
        `A.yf[cell_idx] = 4'd5;

        section("PROG, op_done never comes (set-up wait)");
        od_mode = OD_NEVER;
        start_pulse_monitor(1);
        clear_activity();
        spi_send(build_host_pulse_word(8'd3, 8'd5, cell_addr), CMD_PROG);
        wait_idle(OP_DONE_TIMEOUT_CYC + 100);
        $display("MARK PROG_accept %0t", accept_t);
        $display("MARK abort %0t", accept_t + (idle_cyc - accept_cyc) * T_CLK);
        zoom(accept_t + (idle_cyc - accept_cyc - 10) * T_CLK, accept_t + (idle_cyc - accept_cyc + 10) * T_CLK);
        check(idle_cyc - accept_cyc >= OP_DONE_TIMEOUT_CYC && idle_cyc - accept_cyc <= OP_DONE_TIMEOUT_CYC + 4,
              $sformatf("controller gave up %0d cycles after the accept (watchdog %0d)", idle_cyc - accept_cyc, OP_DONE_TIMEOUT_CYC));
        check(n_mode_cyc[P_PROG] == 0, $sformatf("no PROG pulse on the pins (%0d cycles)", n_mode_cyc[P_PROG]));
        check(cell_weight == 5, $sformatf("cell unchanged (weight %0d)", cell_weight));
        check(`W.ctrl_error, "error flag (op_timeout) set");
        check(`C.state == S_IDLE && !`W.ctrl_busy && `W.sel_WL == '0 && `W.sel_BL == '0 && `W.pulses == P_HIZ,
              "back to idle, selectors released, mode HIZ");

        section("MISO status shows the error");
        spi_send(build_host_ann_word(8'd0, '0), CMD_HIZ);
        check(miso_rx[2], $sformatf("status bit 2 (error) = %0d in the next MISO frame", miso_rx[2]));
        wait_idle();

        section("PROG, set-up answered but ack never comes");
        od_mode = OD_SETUP_ONLY;
        start_pulse_monitor(1);
        clear_activity();
        spi_send(build_host_pulse_word(8'd3, 8'd5, cell_addr), CMD_PROG);
        wait_idle(OP_DONE_TIMEOUT_CYC + 200);
        t0 = (p_start.size() > 0) ? p_start[p_start.size() - 1] + p_len[p_len.size() - 1] : accept_cyc;
        check(p_start.size() == 3, $sformatf("the 3 pulses were applied (%0d)", p_start.size()));
        check(cell_weight == 8, $sformatf("cell 5 -> %0d (expected 8)", cell_weight));
        check(idle_cyc - t0 >= OP_DONE_TIMEOUT_CYC && idle_cyc - t0 <= OP_DONE_TIMEOUT_CYC + 4,
              $sformatf("controller gave up %0d cycles after the last pulse (watchdog %0d)", idle_cyc - t0, OP_DONE_TIMEOUT_CYC));
        check(`W.ctrl_error, "error flag set");

        section("READ, op_done never comes");
        od_mode = OD_NEVER;
        clear_activity();
        spi_send(build_host_ann_word(8'd8, cell_addr), CMD_READ);
        wait_idle(OP_DONE_TIMEOUT_CYC + 100);
        check(n_mode_cyc[P_READ] >= OP_DONE_TIMEOUT_CYC - 2 && n_mode_cyc[P_READ] <= OP_DONE_TIMEOUT_CYC + 2,
              $sformatf("mode READ held %0d cycles, then aborted (watchdog %0d)", n_mode_cyc[P_READ], OP_DONE_TIMEOUT_CYC));
        check(n_read_done == 0, $sformatf("no read_done (%0d)", n_read_done));
        check(`W.ctrl_error, "error flag set");

        section("A normal READ afterwards clears the error");
        od_mode = OD_NORMAL;
        do_read(8);
        check(!`W.ctrl_error, "error flag cleared by the accepted READ");
    endtask

    // 2. the host stops sending pixels
    task automatic t_timeout_collect();
        int last_acc;
        set_cell(1, 2, 5, 7);
        load_set_A();
        section("INF: host stops after 10 pixels");
        clear_activity();
        inf_send_pixels(10);
        last_acc = accept_cyc;
        $display("MARK last_pixel_accept %0t", accept_t);
        wait_idle(COLLECT_TIMEOUT_CYC + 1000);
        $display("MARK abort %0t", accept_t + (idle_cyc - last_acc) * T_CLK);
        zoom(accept_t + (idle_cyc - last_acc - 10) * T_CLK, accept_t + (idle_cyc - last_acc + 10) * T_CLK);
        check(n_accept == 11, $sformatf("%0d frames accepted (start + 10 pixels)", n_accept));
        check(idle_cyc - last_acc >= COLLECT_TIMEOUT_CYC && idle_cyc - last_acc <= COLLECT_TIMEOUT_CYC + 4,
              $sformatf("controller gave up %0d cycles after the 10th pixel (watchdog %0d)", idle_cyc - last_acc, COLLECT_TIMEOUT_CYC));
        check(n_mode_cyc[P_INF] == 0, $sformatf("no INF cycle on the pins (%0d)", n_mode_cyc[P_INF]));
        check(`W.ctrl_error, "error flag set");
        check(!`W.result_valid && !irq, "no result: result_valid = 0, irq = 0");
        check(`C.state == S_IDLE, "back to idle");

        section("A full INF afterwards starts from pixel 0");
        run_inf();
        check(out_buf[71] == 108 && !`W.ctrl_error, $sformatf("output 71 = %0d, error flag cleared", out_buf[71]));
    endtask

    // 3. frames the chip must drop
    task automatic bad_frame(input string what, input logic [WORD_WIDTH-1:0] data, input logic [2:0] cmd,
                             input bit iface_accepts);
        int w0;
        section(what);
        w0 = `A.yf[cell_idx];
        clear_activity();
        mark("bad_frame");
        zoom($time + 3500ns, $time + 4200ns);           // end of the frame and the 40 cycles after it
        spi_send(data, cmd);
        repeat (40) @(posedge clk);
        check(n_host_valid == 1, "frame received (host_valid)");
        check(n_accept == (iface_accepts ? 1 : 0),
              $sformatf("parallel interface %s the word (ctrl_valid %0d)", iface_accepts ? "passes" : "drops", n_accept));
        check(n_not_idle == 0 && n_mode_cyc[P_HIZ] == n_mode_cyc.sum() && n_sel_on == 0,
              $sformatf("controller stayed in S_IDLE, no selector and no pulse on the pins (%0d cycles out of idle)", n_not_idle));
        check(cell_weight == w0, $sformatf("cell unchanged (weight %0d)", cell_weight));
    endtask

    task automatic t_bad_frames();
        set_cell(1, 2, 5, 7);
        `A.yf[cell_idx] = 4'd6;
        bad_frame("READ with reserved bits = 0x55", build_host_ann_word(8'd6, cell_addr) | 32'h55, CMD_READ, 0);
        bad_frame("INF start with reserved bits = 0x01", 32'h1, CMD_INF, 0);
        bad_frame("PROG with pulse_num = 0", build_host_pulse_word(8'd0, 8'd5, cell_addr), CMD_PROG, 1);
        bad_frame("PROG with pulse_width = 0", build_host_pulse_word(8'd3, 8'd0, cell_addr), CMD_PROG, 1);
        bad_frame("ERASE with pulse_num = 0", build_host_pulse_word(8'd0, 8'd2, cell_addr), CMD_ERASE, 1);
        bad_frame("HIZ frame", build_host_ann_word(8'd0, cell_addr), CMD_HIZ, 0);

        section("Ignored pulse_num = 0 frame vs a pending error flag");
        od_mode = OD_NEVER;
        spi_send(build_host_ann_word(8'd6, cell_addr), CMD_READ);
        wait_idle(OP_DONE_TIMEOUT_CYC + 100);
        od_mode = OD_NORMAL;
        check(`W.ctrl_error, "error flag set by a READ without op_done");
        spi_send(build_host_pulse_word(8'd0, 8'd5, cell_addr), CMD_PROG);
        repeat (40) @(posedge clk);
        check(!`W.ctrl_error,
              "current RTL: the ignored frame still clears the error flag (accept is asserted for pulse_num = 0)");

        section("A good READ afterwards works");
        do_read(6);
    endtask

    // 4. frames that arrive while the controller is busy
    task automatic t_busy_frame();
        int bad_busy;
        set_cell(2, 7, 3, 40);
        `A.yf[cell_idx] = 4'd0;
        set_cell(1, 2, 5, 7);
        `A.yf[cell_idx] = 4'd0;

        section("PROG 4 x 250 cycles; PROG and READ of another cell arrive while busy");
        start_pulse_monitor(1);
        clear_activity();
        spi_send(build_host_pulse_word(8'd4, 8'd250, cell_addr), CMD_PROG);
        mark("frame2_PROG_other_cell");
        spi_send(build_host_pulse_word(8'd5, 8'd1, pack_ann_addr(2'd2, 4'd7, 4'd3, 6'd40)), CMD_PROG);
        mark("frame3_READ_other_cell");
        spi_send(build_host_ann_word(8'd9, pack_ann_addr(2'd2, 4'd7, 4'd3, 6'd40)), CMD_READ);
        wait_idle();
        zoom(accept_t - 4000ns, accept_t + 10500ns);
        bad_busy = 0;
        for (int i = 1; i < busy_at_frame.size(); i++) bad_busy += !busy_at_frame[i];
        check(busy_at_frame.size() == 3 && bad_busy == 0,
              $sformatf("frames 2 and 3 were received while busy (%0d frames, %0d not busy)", busy_at_frame.size(), bad_busy));
        check(p_start.size() == 4 && p_len[0] == 250, $sformatf("only the first PROG ran: %0d pulses of %0d cycles",
                                                                p_start.size(), p_len.size() ? p_len[0] : 0));
        check(p_bad_sel == 0, "selectors stayed on the first cell during every pulse");
        check(cell_weight == 4, $sformatf("first cell 0 -> %0d (expected 4)", cell_weight));
        check(`A.yf[cidx(2, 7, 3, 40)] == 0, $sformatf("other cell unchanged (%0d)", `A.yf[cidx(2, 7, 3, 40)]));
        check(n_read_done == 0 && n_mode_cyc[P_READ] == 0, "no READ was done");

        section("After idle, the PROG of the other cell is accepted");
        set_cell(2, 7, 3, 40);
        do_pulse_cmd(1, 5, 1, 0, 5);
    endtask

    // 5. reset in the middle of an operation
    task automatic t_reset_mid();
        set_cell(1, 2, 5, 7);
        `A.yf[cell_idx] = 4'd0;

        section("Reset during a PROG pulse train (5 x 100 cycles)");
        start_pulse_monitor(1);
        spi_send(build_host_pulse_word(8'd5, 8'd100, cell_addr), CMD_PROG);
        while (p_start.size() < 3) @(posedge clk);
        repeat (20) @(posedge clk);
        zoom($time - 1000ns, $time + 600ns);
        reset_chip(5);
        repeat (20) @(posedge clk);
        check(`W.pulses == P_HIZ && `W.sel_WL == '0 && `W.sel_BL == '0, "after reset: mode HIZ, selectors 0");
        check(`C.state == S_IDLE && !`W.ctrl_busy && !`W.ctrl_error, "after reset: controller idle, no error");
        check(p_start.size() == 3, $sformatf("no pulse after the reset (%0d pulses in total)", p_start.size()));
        check(cell_weight == 3, $sformatf("cell kept the 3 steps applied before the reset (weight %0d)", cell_weight));

        section("READ after the reset returns the weight left in the cell");
        do_read(3);

        section("Reset during INF compute");
        load_set_A(1);
        inf_monitor_reset();
        inf_send_pixels();
        while (`C.state != S_COMPUTE) @(posedge clk);
        repeat (100) @(posedge clk);
        reset_chip(5);
        inf_mon = 0;
        repeat (40) @(posedge clk);
        check(`W.pulses == P_HIZ && `W.sel_WL == '0 && `W.sel_BL == '0 && `W.sel_COL_MUX == '0,
              "after reset: mode HIZ, all selectors 0");
        check(`C.state == S_IDLE && !`W.start && !`W.dsa_clear && !`W.act_start, "after reset: controller idle, no strobe");
        check(`W.cols_captured == 0 && !`W.result_valid && !irq, "after reset: no columns stored, result_valid = 0, irq = 0");
        check(dut.acc_out == '0 && dut.act_out == '0, "after reset: all 16 accumulators and activations 0");

        section("A full INF after the reset is correct");
        run_inf();
    endtask

    // 6. op_done already high (open question O1)
    task automatic t_op_done_high();
        set_cell(1, 2, 5, 7);
        `A.yf[cell_idx] = 4'd1;
        od_mode = OD_HIGH;
        section("READ with op_done held high (O1)");
        clear_activity();
        spi_send(build_host_ann_word(8'd1, cell_addr), CMD_READ);
        wait_idle();
        zoom(accept_t - 100ns, accept_t + 150ns);
        check(n_mode_cyc[P_READ] == 1,
              $sformatf("current RTL: mode READ lasts %0d cycle when op_done is already high (O1)", n_mode_cyc[P_READ]));
        check(n_read_done == 1 && `W.ctrl_read_data == 1 && `W.ctrl_read_match,
              $sformatf("read_done once, read_data = %0d, match = %0d", `W.ctrl_read_data, `W.ctrl_read_match));

        section("PROG with op_done held high");
        do_pulse_cmd(1, 3, 5, 0, 3);
        od_mode = OD_NORMAL;
    endtask

    // 7. edge values of the pulse fields and the weight range
    task automatic t_saturation();
        set_cell(1, 2, 5, 7);
        section("PROG past 15: cell 14, 3 pulses -> 15");
        do_pulse_cmd(1, 3, 2, 14, 15);
        section("ERASE past 0: cell 1, 3 pulses -> 0");
        do_pulse_cmd(0, 3, 2, 1, 0);
        section("pulse_width = 1: 4 pulses of 1 cycle");
        do_pulse_cmd(1, 4, 1, 0, 4);
        section("pulse_width = 255: 1 pulse of 255 cycles");
        do_pulse_cmd(1, 1, 255, 0, 1);
        section("pulse_num = 255, pulse_width = 1: cell -> 15");
        do_pulse_cmd(1, 255, 1, 0, 15);
    endtask

    // 8. INF with extreme data
    task automatic t_inf_extremes();
        section("All weights 15, all pixels 255: every output 255");
        load_uniform(15, 255);
        run_inf();
        check(last_n_sat == 256, $sformatf("reference: %0d of 256 outputs at 255", last_n_sat));
        section("All weights 15, all pixels 0: every output 0");
        load_uniform(15, 0);
        run_inf();
        check(last_n_zero == 256, $sformatf("reference: %0d of 256 outputs at 0", last_n_zero));
        section("All weights 0, all pixels 255: every output 0");
        load_uniform(0, 255);
        run_inf();
        check(last_n_zero == 256, $sformatf("reference: %0d of 256 outputs at 0", last_n_zero));
    endtask

    // 9. a full flow in one run
    task automatic t_full_flow();
        set_cell(1, 2, 5, 7);
        section("1 PROG cell 0 -> 3");
        do_pulse_cmd(1, 3, 5, 0, 3);
        section("2 READ expected 3");
        do_read(3);
        section("3 ERASE cell 3 -> 1");
        do_pulse_cmd(0, 2, 2, 3, 1);
        section("4 READ expected 1");
        do_read(1);
        section("5 INF set A with the cell from steps 1-4");
        load_set_A(1);
        run_inf();
        check(out_buf[71] == 108, $sformatf("output 71 = %0d (71 + 1 x pixel 37 = 108)", out_buf[71]));
        check(!irq, "irq cleared by reading the result");
        section("6 second INF (set B) replaces the result");
        load_set_B();
        run_inf();
        check(rv_dropped, "result_valid went low at the new INF until its result was stored");
        check(!irq, "irq cleared by reading the result");
    endtask

    // 10. random regression
    task automatic t_random();
        int unsigned s, seed;
        int model [int];
        int n_pe = 0, n_rd = 0, w_bad = 0, rd_bad = 0, m_bad = 0, err = 0;
        if (!$value$plusargs("SEED=%d", seed)) seed = 1;
        s = seed;
        section($sformatf("40 random PROG / ERASE / READ (seed %0d)", seed));
        for (int i = 0; i < 40; i++) begin
            int op, pe, sa, row, col, n, w, e, k;
            void'(lcg(s)); op  = (s >> 16) % 3;
            void'(lcg(s)); pe  = (s >> 16) % 4;  sa = (s >> 20) % 16;
            void'(lcg(s)); row = (s >> 16) % 16; col = (s >> 22) % 64;
            void'(lcg(s)); n   = 1 + (s >> 16) % 6; w = 1 + (s >> 24) % 8;
            set_cell(pe, sa, row, col);
            k = cell_idx;
            if (!model.exists(k)) model[k] = `A.yf[k];
            if (op < 2) begin
                spi_send(build_host_pulse_word(8'(n), 8'(w), cell_addr), (op == 0) ? CMD_PROG : CMD_ERASE);
                wait_idle();
                model[k] = (op == 0) ? ((model[k] + n > 15) ? 15 : model[k] + n) : ((model[k] - n < 0) ? 0 : model[k] - n);
                w_bad += (`A.yf[k] != model[k]);
                n_pe++;
            end else begin
                void'(lcg(s));
                e = ((s >> 16) % 2) ? model[k] : (s >> 20) % 16;
                spi_send(build_host_ann_word(8'(e), cell_addr), CMD_READ);
                wait_idle();
                rd_bad += (`W.ctrl_read_data != model[k]);
                m_bad  += (`W.ctrl_read_match != (e == model[k]));
                n_rd++;
            end
            err += `W.ctrl_error;
        end
        check(w_bad == 0, $sformatf("cell weights = model after each of %0d PROG / ERASE (%0d differ)", n_pe, w_bad));
        check(rd_bad == 0, $sformatf("read_data = model in %0d READs (%0d differ)", n_rd, rd_bad));
        check(m_bad == 0, $sformatf("read_match correct in %0d READs (%0d differ)", n_rd, m_bad));
        check(err == 0, "no error flag");

        section("Random INF 1: 1 cell in 64, weights 1-15, pixels 0-255");
        load_random(seed * 7 + 1, 64, 15, 255);
        run_inf();
        section("Random INF 2: 1 cell in 16, weights 1-3, pixels 0-15");
        load_random(seed * 7 + 2, 16, 3, 15);
        run_inf();
        section("Random INF 3: 1 cell in 256, weights 1-15, pixels 0-63");
        load_random(seed * 7 + 3, 256, 15, 63);
        run_inf();
    endtask

    //--------------------------------------------------------------------------
    // Scenario
    //--------------------------------------------------------------------------

    initial begin
        if (!$value$plusargs("MODE=%s", mode)) mode = "prog";
        $display("MODE %s", mode);
        set_cell(1, 2, 5, 7);
        for (int p = 0; p < INPUT_VECTOR_LEN; p++) pix[p] = 8'(p);
        repeat (5) @(posedge clk);
        rst_n = 1;
        repeat (10) @(posedge clk);
        mark("reset_done");

        case (mode)
            "prog":            t_prog();
            "erase":           t_erase();
            "read":            t_read();
            "inf":             t_inf();
            "inf_random":      t_inf_random();
            "timeout_op_done": t_timeout_op_done();
            "timeout_collect": t_timeout_collect();
            "bad_frames":      t_bad_frames();
            "busy_frame":      t_busy_frame();
            "reset_mid":       t_reset_mid();
            "op_done_high":    t_op_done_high();
            "saturation":      t_saturation();
            "inf_extremes":    t_inf_extremes();
            "full_flow":       t_full_flow();
            "random":          t_random();
            "piso":            t_piso();
            default: $fatal(1, "unknown +MODE=%s (see tb/full_chip/README.md)", mode);
        endcase

        section("done");
        repeat (20) @(posedge clk);
        $display("RESULT %s %s %0d/%0d", mode, (n_fail == 0) ? "PASS" : "FAIL", n_pass, n_pass + n_fail);
        $finish;
    end

    // watchdog (the collection timeout alone is 2^20 cycles = 10.5 ms)
    initial begin
        #60ms;
        $display("RESULT %s FAIL timeout of the test bench", mode);
        $finish;
    end

endmodule
