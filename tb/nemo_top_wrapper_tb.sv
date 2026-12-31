//------------------------------------------------------------------------------
// nemo_top_wrapper_tb.sv
//------------------------------------------------------------------------------
// End-to-end test of nemo_top_wrapper <-> ann_controller integration.
// The host is modelled at the pads (SPI: sclk / mosi / csn); a behavioural
// model of the analog Y-Flash array and of the digital datapath sits on the
// core boundaries.
//
//   T1  idle state after reset
//   T2  PROG via SPI at the max address  (PE3 SA15 ROW15 COL63), pulse_num=10,
//       pulse_width=TPROG (frame fields): exactly 10 PROG pulses of TPROG cycles,
//       PULSE_GAP between, no READ
//       (no verify step, Rev 6), sel_WL bit 255 / sel_BL bit 255 -> cell = 0xA
//   T3  PROG via SPI at a second address (PE 1, SA 2, ROW 5, COL 7), pulse_num=3
//   T4  READ-compare via SPI (expected weight in the payload)
//   T4b READ holds mode READ until op_done (core answers 30 cycles late)
//   T5  ERASE via SPI, pulse_num=15, pulse_width=TERASE: 15 pulses of
//       TERASE cycles (cell 1 cleared, cell 2 untouched)
//   T5b PROG / ERASE with pulse_num=0 or pulse_width=0 are ignored (no pulse,
//       not busy)
//   T5c pulse_num and pulse_width are latched at command accept (another PROG
//       frame with other values, received while busy, has no effect)
//   Every PROG / ERASE pulse of the run is checked against the pulse_width
//   value latched at its accept.
//   T6  READ frame with non-zero reserved bits is rejected
//   T7  HIZ frame does nothing
//   T8  INF (Rev 8 schedule, NEMO CS-IMC Architecture Brief Rev. 1.0 §6 with
//       MSB-first bit order, pipelined bit-steps): start frame + 256 pixel
//       frames over SPI, then 16 column positions x 8 bit-planes of TINF = 1
//       cycle (one ADC conversion), mode INF for the whole sweep.  Checked
//       every INF cycle: sel_BL = columns k, 16+k, 32+k, 48+k of every PE
//       (held for exactly 8 planes, columns back to back),
//       sel_COL_MUX = one-hot k (= the column-mux input of those columns, equal to
//       every 16-column group of sel_BL), sel_WL = plane b7..b0 of every
//       pixel.  Also checked: one INF run of 16 x 8 + 1 cycles, number and
//       timing of start / dsa_clear / tree_result_valid / act_start, and all
//       256 outputs against an independent reference (LSB-first sum of per-SA
//       7-bit-clipped tree results).
//   T9  irq once per inference, 64-word MISO readback of the 256 outputs,
//       re-read, and the 2048-bit PISO stream
//   T10 second INF: result_valid cleared at inf_start, new 256 outputs
//   MISO status bits are also checked on idle / busy frames in T7 / T8.
//   T11 SPI frame aborted after 20 bits; next frame still decoded correctly
//   T12 host program-and-verify: PROG n pulses, READ-compare -> match bit;
//       a stuck cell still completes PROG (no retries), the READ-compare
//       reports the mismatch, the error bit stays 0
//   T13 reset during an operation: synchronised release, clean restart
//   T14 READ result returned on MISO in the frame after the READ
//   T15 analog core never answers op_done -> watchdog abort, error bit
//       (PROG and READ)
//   T16 host stops sending pixels mid-INF -> watchdog abort, error bit
//   Every test also checks: exactly one controller beat per SPI frame.
//   Whole run: in PROG / ERASE / READ mode the selectors are one-hot and do
//   not change; they are set before the mode starts and released after it
//   ends; they are 0 while the controller is idle.
//
// Mock analog core:
//   cell             = (sel_WL one-hot bit SA*16+ROW, sel_BL one-hot bit PE*64+COL)
//   op_done          = 1 (core always ready) unless a test clears op_done_en
//   PROG pulse       : yf_cell[cell] += 1 per pulse (saturates at 15)
//   ERASE pulse      : yf_cell[cell] -= 1 per pulse (saturates at 0)
//   weight_read_data = yf_cell[cell]
//   Inference read   : the ADC holds the code of the last INF cycle (rows =
//                      sel_WL, column-mux input k = one-hot sel_COL_MUX); for PE
//                      pe, ADC/tree g, SA s it is min(sum_r
//                      yf_cell[pe,s,r,g*16+k] * sel_WL[s*16+r], 127)
//
// Mock digital datapath (Roman's blocks, behavioural):
//   adder tree : registers on the FALLING edge (addr_tree_Nir_flow since
//                2026-12-30): with 'start' high it samples the 16 held ADC
//                codes of each tree and sums them; tree_result_valid follows
//                start by half a cycle
//   DSA        : at the rising edge, on tree_result_valid acc <= (acc << 1) +
//                tree (MSB-first accumulation); with dsa_clear it LOADS the
//                tree result instead (acc <= tree; dsa.sv since 2026-12-31),
//                dsa_clear alone clears
//   act_sat    : on act_start, ACT_LATENCY cycles later act_out = sat8(acc >>
//                ACT_SHIFT) for all 16 trees, act_valid high for 4 cycles
//
// MISO response frame (35 bits, MSB first) = {result[31:0], error, busy, valid}
//   after a READ frame: {match, 7'h00, addr[15:0], data[7:0], error, busy, read_valid}
// irq is a level: set by a new result, cleared by the read frame that returns it.
//------------------------------------------------------------------------------

`timescale 1ns/1ps

import ann_arch_pkg::*;
import parallel_interface_pkg::*;
import controller_pkg::*;

module nemo_top_wrapper_tb;

    //--------------------------------------------------------------------------
    // Timing
    //--------------------------------------------------------------------------
    localparam time CLK_HALF  = 5ns;    // 100 MHz simulation clock (all checks in cycles)
    localparam time SCLK_HALF = 50ns;   // 10 MHz SPI clock (asynchronous to clk)
    localparam int  TREE_LATENCY     = T_INF_TREE;   // adder tree: start -> tree_result_valid
    localparam int  ACT_LATENCY      = 1;            // act_start -> act_valid (act_sat register)
    localparam int  ACT_SHIFT        = 10;           // mock requantisation: act = sat8(acc >> 10)
    localparam int  OP_DONE_TO       = 1000;    // shortened watchdogs for simulation
    localparam int  COLLECT_TO       = 20000;   // > one SPI frame (~390 clk)

    localparam int  STEPS_PER_INF    = NUM_COL_POS * ACT_WIDTH;     // 128 bit-steps
    localparam int  WIN_CYC_PER_COL  = ACT_WIDTH * TINF;            // 8 plane-window cycles per column
    localparam int  RESULT_WORDS     = OUTPUT_BITS / WORD_WIDTH;    // 64

    localparam logic [2:0] P_HIZ   = 3'b000;
    localparam logic [2:0] P_READ  = 3'b001;
    localparam logic [2:0] P_PROG  = 3'b010;
    localparam logic [2:0] P_ERASE = 3'b011;
    localparam logic [2:0] P_INF   = 3'b100;

    //--------------------------------------------------------------------------
    // DUT signals
    //--------------------------------------------------------------------------
    logic        clk = 0, rst_n = 0;
    logic        sclk = 0, mosi = 0, csn = 1;
    logic        miso, irq, piso_out, dft0_buff, dft1_buff;
    logic        scan_en = 0;
    logic [PULSE_NUM_WIDTH-1:0] pulse_num = 8'd1;   // PROG/ERASE pulse count for the next frame
    // PROG/ERASE pulse width for the next frame (clk cycles).  The testbench uses
    // TPROG for PROG and TERASE for ERASE (non-default values on purpose).
    localparam int TPROG  = 5;
    localparam int TERASE = 3;
    logic [PULSE_WIDTH_WIDTH-1:0] pulse_width = 8'(TPROG);
    int   exp_pw = 0;                                // pulse_width latched at the last accept

    logic                          ann_reset;
    logic [NUM_WL-1:0]             sel_WL;
    logic [NUM_BL-1:0]             sel_BL;
    logic [NUM_COL_POS-1:0]        sel_COL_MUX;
    logic [2:0]                    pulses;
    logic                          analog_data_clk;
    logic                          op_done;
    logic [ANN_WEIGHT_WIDTH-1:0]   weight_read_data;

    logic                          dsa_clear, start, act_start;

    logic [NUM_TREES-1:0]           tree_result_valid;
    logic [NUM_TREES*ACC_WIDTH-1:0] acc_out;
    logic [NUM_TREES-1:0]           act_valid = '0;
    logic [RESULT_BITS-1:0]         act_out   = '0;

    always #(CLK_HALF) clk = ~clk;

    nemo_top_wrapper #(
        .OP_DONE_TIMEOUT (OP_DONE_TO),
        .COLLECT_TIMEOUT (COLLECT_TO)
    ) dut (
        .clk(clk), .rst_n(rst_n),
        .sclk(sclk), .mosi(mosi), .miso(miso), .csn(csn),
        .irq(irq), .scan_en(scan_en), .piso_out(piso_out),
        .dft0_buff(dft0_buff), .dft1_buff(dft1_buff),
        .ann_reset(ann_reset), .sel_WL(sel_WL), .sel_BL(sel_BL), .sel_COL_MUX(sel_COL_MUX), .pulses(pulses),
        .analog_data_clk(analog_data_clk),
        .op_done(op_done), .weight_read_data(weight_read_data),
        .dsa_clear(dsa_clear), .start(start), .act_start(act_start),
        .host_pe_addr(), .host_col_addr(),
        .tree_result_valid(tree_result_valid), .acc_out(acc_out),
        .act_valid(act_valid), .act_out(act_out)
    );

    //--------------------------------------------------------------------------
    // Mock analog Y-Flash array
    //--------------------------------------------------------------------------
    logic [ANN_WEIGHT_WIDTH-1:0] yf_cell [0:TOTAL_WEIGHT_LOCATIONS-1];
    logic [ANN_WEIGHT_WIDTH-1:0] yf_save [0:TOTAL_WEIGHT_LOCATIONS-1];   // T8-T10 backdoor load
    ann_addr_t core_addr;           // cell picked by the one-hot selectors
    bit        core_sel_ok;         // exactly one WL and one BL selected

    // Index of the lowest set bit (0 if none)
    function automatic int lsb_idx(input logic [NUM_WL-1:0] v);
        for (int i = 0; i < NUM_WL; i++) if (v[i]) return i;
        return 0;
    endfunction

    // sel_BL during INF at column position k: bits PE*64 + g*16 + k
    function automatic logic [NUM_BL-1:0] col_pattern(input int k);
        logic [NUM_BL-1:0] v;
        v = '0;
        for (int i = k; i < NUM_BL; i += NUM_COL_POS) v[i] = 1'b1;
        return v;
    endfunction

    function automatic logic [NUM_WL-1:0] wl_onehot(input ann_addr_t a);
        return NUM_WL'(1) << wl_index(a);
    endfunction

    function automatic logic [NUM_BL-1:0] bl_onehot(input ann_addr_t a);
        return NUM_BL'(1) << bl_index(a);
    endfunction

    always_comb begin
        int wl, bl;
        wl = lsb_idx(sel_WL);
        bl = lsb_idx(sel_BL);
        core_addr   = pack_ann_addr(PE_ID_WIDTH'(bl / SA_COLS), SA_ID_WIDTH'(wl / SA_ROWS),
                                    ROW_ID_WIDTH'(wl % SA_ROWS), COL_ID_WIDTH'(bl % SA_COLS));
        core_sel_ok = ($countones(sel_WL) == 1) && ($countones(sel_BL) == 1);
    end

    bit    op_done_en = 1;          // T4b / T15: core stops answering
    assign op_done          = op_done_en;
    assign weight_read_data = yf_cell[core_addr];

    initial for (int i = 0; i < TOTAL_WEIGHT_LOCATIONS; i++) yf_cell[i] = '0;

    ann_addr_t a_stuck = '0;
    bit        stuck_en = 0;      // T12: this cell ignores PROG pulses

    // One conductance step per pulse (counted on the pulse's first cycle)
    logic [2:0] pulses_q = '0;
    always @(posedge clk) begin
        if (pulses == P_PROG && pulses_q != P_PROG && !(stuck_en && core_addr == a_stuck)) begin
            if (yf_cell[core_addr] != '1) yf_cell[core_addr] <= yf_cell[core_addr] + 1'b1;
        end else if (pulses == P_ERASE && pulses_q != P_ERASE) begin
            if (yf_cell[core_addr] != '0) yf_cell[core_addr] <= yf_cell[core_addr] - 1'b1;
        end
        pulses_q <= pulses;
    end

    // Per-SA ADC code: min(sum_r W * bit, 127) for column 'col' of PE 'pe'
    function automatic int adc_code(input int pe, input int sa, input int col,
                                    input logic [INPUT_VECTOR_LEN-1:0] bits);
        int p;
        p = 0;
        for (int r = 0; r < SA_ROWS; r++)
            if (bits[sa*SA_ROWS + r])
                p += int'(yf_cell[pack_ann_addr(PE_ID_WIDTH'(pe), SA_ID_WIDTH'(sa),
                                                ROW_ID_WIDTH'(r), COL_ID_WIDTH'(col))]);
        return (p > 127) ? 127 : p;
    endfunction

    // Adder-tree input of tree t (= pe*4 + g) at column position k
    function automatic int tree_sum(input int t, input int k,
                                    input logic [INPUT_VECTOR_LEN-1:0] bits);
        int pe, g, s;
        pe = t / ADCS_PER_SA;
        g  = t % ADCS_PER_SA;
        s  = 0;
        for (int sa = 0; sa < NUM_SA; sa++)
            s += adc_code(pe, sa, g * COL_MUX_RATIO + k, bits);
        return s;
    endfunction

    //--------------------------------------------------------------------------
    // Mock digital datapath (Roman): 16 adder trees + DSA + act_sat
    //--------------------------------------------------------------------------
    logic                    tree_v   = 1'b0;  // tree out_valid (falling-edge register)
    int                      tree_val [NUM_TREES];
    logic [ACC_WIDTH-1:0]    acc_m    [NUM_TREES];
    // ADC sample-and-hold: rows / column position of the last INF cycle
    logic [NUM_WL-1:0]       adc_wl = '0;
    int                      adc_k  = 0;

    initial for (int t = 0; t < NUM_TREES; t++) acc_m[t] = '0;

    // adder tree: falling edge, samples the held ADC codes while start is high
    always @(negedge clk) begin
        if (start)
            for (int t = 0; t < NUM_TREES; t++) tree_val[t] <= tree_sum(t, adc_k, adc_wl);
        tree_v <= start;
    end

    always @(posedge clk) begin
        // DSA: MSB-first shift-and-add on each tree result; dsa_clear = load
        if (tree_result_valid[0])
            for (int t = 0; t < NUM_TREES; t++)
                acc_m[t] <= (dsa_clear ? '0 : (acc_m[t] << 1)) + ACC_WIDTH'(tree_val[t]);
        else if (dsa_clear)
            for (int t = 0; t < NUM_TREES; t++) acc_m[t] <= '0;
        // ADCs convert while the mode is INF and hold the last code
        if (pulses == P_INF) begin
            adc_wl = sel_WL;
            adc_k  = lsb_idx(NUM_WL'(sel_COL_MUX));    // 16:1 column-mux select (muxes in front of the ADCs)
        end
    end
    assign tree_result_valid = {NUM_TREES{tree_v}};
    always_comb for (int t = 0; t < NUM_TREES; t++) acc_out[t*ACC_WIDTH +: ACC_WIDTH] = acc_m[t];

    function automatic logic [7:0] sat8(input longint v);
        return (v > 255) ? 8'd255 : 8'(v);
    endfunction

    int         irq_cnt = 0;
    bit         irq_q   = 0;
    bit         chk_rv = 0;
    int         rv_clear_ok = 0, rv_clear_bad = 0;   // result_valid after inf_start
    int         act_lat_err = 0;

    always @(posedge clk) begin
        if (act_start) begin
            logic [RESULT_BITS-1:0] a;
            for (int t = 0; t < NUM_TREES; t++)
                a[t*8 +: 8] = sat8(longint'(acc_m[t]) >> ACT_SHIFT);
            fork
                begin
                    repeat (ACT_LATENCY - 1) @(posedge clk);
                    act_out   <= a;
                    act_valid <= '1;
                    repeat (4) @(posedge clk);
                    act_valid <= '0;
                end
            join_none
        end
        if (irq && !irq_q) irq_cnt++;     // irq is a level: count rising edges
        irq_q = irq;
        if (chk_rv) begin
            if (dut.result_valid) rv_clear_bad++; else rv_clear_ok++;
            chk_rv = 0;
        end
        if (dut.ctrl_inf_start) chk_rv = 1;
    end

    //--------------------------------------------------------------------------
    // Independent reference: LSB-first sum of the clipped tree results
    //   out[pe*64 + g*16 + k] = sat8( (sum_b tree(pe,g,k,b) << b) >> ACT_SHIFT )
    //--------------------------------------------------------------------------
    logic [7:0]          pix [0:INPUT_VECTOR_LEN-1];
    logic [OUTPUT_BITS-1:0] exp_out, prev_out;

    function automatic logic [INPUT_VECTOR_LEN-1:0] plane_of(input int b);
        logic [INPUT_VECTOR_LEN-1:0] v;
        for (int i = 0; i < INPUT_VECTOR_LEN; i++) v[i] = pix[i][b];
        return v;
    endfunction

    task automatic compute_reference();
        logic [INPUT_VECTOR_LEN-1:0] pl [ACT_WIDTH];
        for (int b = 0; b < ACT_WIDTH; b++) pl[b] = plane_of(b);
        for (int t = 0; t < NUM_TREES; t++)
            for (int k = 0; k < NUM_COL_POS; k++) begin
                longint acc;
                int o;
                acc = 0;
                for (int b = 0; b < ACT_WIDTH; b++) acc += longint'(tree_sum(t, k, pl[b])) << b;
                o = (t / ADCS_PER_SA) * SA_COLS + (t % ADCS_PER_SA) * COL_MUX_RATIO + k;
                exp_out[o*8 +: 8] = sat8(acc >> ACT_SHIFT);
            end
        // the reference must exercise the datapath, not just saturate
        begin
            int n_sat, n_zero, n_mid;
            n_sat = 0; n_zero = 0; n_mid = 0;
            for (int o = 0; o < NUM_OUTPUTS; o++)
                if (exp_out[o*8 +: 8] == 8'd255) n_sat++;
                else if (exp_out[o*8 +: 8] == 8'd0) n_zero++;
                else n_mid++;
            $display("  reference: %0d outputs in 1..254, %0d saturated, %0d zero", n_mid, n_sat, n_zero);
            check(n_mid >= NUM_OUTPUTS * 3 / 4,
                  $sformatf("reference spread: %0d/%0d outputs unsaturated (>= 75%%)", n_mid, NUM_OUTPUTS));
        end
    endtask

    //--------------------------------------------------------------------------
    // Check bookkeeping
    //--------------------------------------------------------------------------
    int n_pass = 0, n_fail = 0;

    function automatic void check(input bit cond, input string msg);
        if (cond) begin
            n_pass++;
            $display("  PASS: %s", msg);
        end else begin
            n_fail++;
            $display("  FAIL: %s  (t=%0t)", msg, $time);
        end
    endfunction

    //--------------------------------------------------------------------------
    // Monitors (posedge sampling = values held during the previous cycle)
    //--------------------------------------------------------------------------
    int unsigned cyc = 0;
    int ctrl_beats = 0, host_frames = 0;
    int prog_cyc = 0, read_cyc = 0, erase_cyc = 0, inf_cyc = 0;
    // pulse shape: count pulses (runs of one code), check widths and gaps
    int prog_pulses = 0, erase_pulses = 0, inf_pulses = 0;
    int pw_err = 0, gap_err = 0, inf_pw_err = 0;
    logic [2:0] mon_q = '0;
    int run_len = 0, hiz_len = 0;
    int dsa_clear_cnt = 0, act_start_cnt = 0, compute_done_cnt = 0, inf_start_cnt = 0;
    int unsigned t_compute_done = 0, t_act_start = 0;
    int start_cnt = 0, tv_cnt = 0;
    int unsigned t_first_inf = 0, t_first_start = 0, t_last_tv = 0;
    int ann_reset_seen = 0;
    int ops_done = 0;          // completed controller operations (busy 1 -> 0)
    bit busy_q   = 0;
    ann_addr_t                   last_read_addr;
    logic [ANN_WEIGHT_WIDTH-1:0] last_read_data;

    // PROG-phase observation
    bit          watch_prog = 0;
    ann_addr_t   exp_addr;
    int          prog_sel_err = 0;

    // Selector discipline (whole run)
    logic [NUM_WL-1:0] sel_wl_q = '0;
    logic [NUM_BL-1:0] sel_bl_q = '0;
    logic [2:0]        pulses_mq = '0;
    int          sel_onehot_err = 0, sel_hold_err = 0, sel_setup_err = 0, sel_release_err = 0;
    int          sel_idle_err = 0;
    int          adc_idle_err = 0;     // sel_COL_MUX must be 0 outside S_COMPUTE

    // INF-phase observation (T8 / T10)
    bit          watch_inf = 0;
    int          inf_idx = 0;                     // INF-mode cycles seen in this inference
    int          win_cyc = 0;                     // plane-window cycles
    int          plane_err = 0, col_err = 0, lane_idle_err = 0;
    int          adc_sel_err = 0, adc_bl_err = 0;        // sel_COL_MUX vs column k / vs sel_BL
    int          dsa_clear_ctx_err = 0, inf_start_ctx_err = 0, act_start_ctx_err = 0;
    int          start_ctx_err = 0, col_hold_err = 0;
    int          tv_in_col = 0;
    int          col_changes = 0;
    logic [COL_SEL_WIDTH-1:0] col_q = '0;

    // Analog clock (analog_data_clk): one rising edge per non-HIZ mode cycle,
    // at the falling edge of clk (middle of the data), full half-period
    // pulses, low while the mode is HIZ.
    int          aclk_edges = 0, mode_cycles = 0;
    int          aclk_phase_err = 0, aclk_hiz_err = 0, aclk_width_err = 0, aclk_x_err = 0;
    int          aclk_edges_read = 0, aclk_edges_prog = 0, aclk_edges_erase = 0, aclk_edges_inf = 0;
    realtime     t_aclk_rise = 0;

    always @(negedge clk)
        if (dut.rst_n_clk && pulses != P_HIZ) mode_cycles++;
    always @(posedge analog_data_clk) begin
        aclk_edges++;
        t_aclk_rise = $realtime;
        if (clk !== 1'b0) aclk_phase_err++;            // must be the falling edge of clk
        if (pulses == P_HIZ) aclk_hiz_err++;            // only while the mode is valid
        case (pulses)
            P_READ:  aclk_edges_read++;
            P_PROG:  aclk_edges_prog++;
            P_ERASE: aclk_edges_erase++;
            P_INF:   aclk_edges_inf++;
            default: ;
        endcase
    end
    always @(negedge analog_data_clk)
        if (dut.rst_n_clk && ($realtime - t_aclk_rise) != CLK_HALF) aclk_width_err++;
    always @(negedge clk) begin
        if (dut.rst_n_clk && $isunknown(analog_data_clk)) aclk_x_err++;
        if (dut.rst_n_clk && pulses == P_HIZ && analog_data_clk !== 1'b0) aclk_hiz_err++;
    end

    // PISO observation (T9)
    int          piso_n = 0;
    logic [OUTPUT_BITS-1:0] piso_bits;

    always @(posedge clk) begin
        if (dut.u_ann_controller.accept) exp_pw <= pulse_width;   // value sent in the accepted frame
        cyc++;
        // pulse-shape monitor: a run of one active code is one pulse
        if (pulses !== mon_q) begin
            if ((mon_q == P_PROG || mon_q == P_ERASE) && run_len != exp_pw) pw_err++;
            if (mon_q == P_INF   && run_len != T_INF_MODE) inf_pw_err++;
            if ((pulses == P_PROG || pulses == P_ERASE) && mon_q == P_HIZ &&
                dut.ctrl_busy && hiz_len != PULSE_GAP &&
                dut.u_ann_controller.pe_left != dut.u_ann_controller.pe_num_reg) gap_err++;
            if (pulses == P_PROG)  prog_pulses++;
            if (pulses == P_ERASE) erase_pulses++;
            if (pulses == P_INF)   inf_pulses++;
            run_len = 0;
            hiz_len = 0;
        end
        run_len++;
        if (pulses == P_HIZ) hiz_len++;
        mon_q = pulses;
        if (dut.ctrl_valid)        ctrl_beats++;
        if (dut.host_valid)        host_frames++;
        if (ann_reset)             ann_reset_seen++;
        if (pulses == P_PROG)      prog_cyc++;
        if (pulses == P_READ) begin
            read_cyc++;
            last_read_addr = core_addr;
            last_read_data = weight_read_data;
        end
        // selectors: one-hot and stable in PROG / ERASE / READ mode, set before
        // the mode starts, released after it ends, 0 when idle.  Not checked
        // while reset is asserted: it clears the mode and the selectors at once.
        if (dut.rst_n_clk) begin
            bit addr_now, addr_prev, sel_same;
            addr_now  = (pulses == P_PROG || pulses == P_ERASE || pulses == P_READ);
            addr_prev = (pulses_mq == P_PROG || pulses_mq == P_ERASE || pulses_mq == P_READ);
            sel_same  = (sel_WL === sel_wl_q) && (sel_BL === sel_bl_q);
            if (addr_now && !core_sel_ok)                      sel_onehot_err++;
            if (addr_now && addr_prev && !sel_same)            sel_hold_err++;
            if (addr_now && pulses_mq == P_HIZ && !sel_same)   sel_setup_err++;
            if (addr_prev && pulses == P_HIZ && !sel_same)     sel_release_err++;
            if (!dut.ctrl_busy && !busy_q && (sel_WL !== '0 || sel_BL !== '0)) sel_idle_err++;
            if (dut.u_ann_controller.state != S_COMPUTE && sel_COL_MUX !== '0)     adc_idle_err++;
        end
        sel_wl_q  = sel_WL;
        sel_bl_q  = sel_BL;
        pulses_mq = pulses;
        if (busy_q && !dut.ctrl_busy) ops_done++;
        busy_q = dut.ctrl_busy;
        if (pulses == P_ERASE)     erase_cyc++;
        if (pulses == P_INF)       inf_cyc++;

        if (dut.ctrl_inf_start) begin
            inf_start_cnt++;
            // must coincide with acceptance of the last pixel
            if (!(dut.ctrl_valid && dut.u_ann_controller.pixel_cnt == INPUT_VECTOR_LEN - 1))
                inf_start_ctx_err++;
        end
        if (dut.u_ann_controller.compute_done) begin
            compute_done_cnt++;
            t_compute_done = cyc;
        end
        if (pulses == P_INF && t_first_inf == 0) t_first_inf = cyc;
        if (dsa_clear)                             dsa_clear_cnt++;   // counted always (T16)

        // PROG: the selectors pick exactly the addressed cell while pulses are applied
        if (watch_prog && pulses == P_PROG)
            if (sel_WL !== wl_onehot(exp_addr) || sel_BL !== bl_onehot(exp_addr)) prog_sel_err++;

        // INF: column sweep, MSB-first planes, datapath strobes
        if (watch_inf) begin
            if (pulses == P_INF) begin
                int k, c, b, kc;
                bit tail;
                // 16 columns of 8 planes back to back, then one tail cycle in
                // which the tree samples b0 of column 15 (column 15, plane b7)
                tail = (inf_idx >= NUM_COL_POS * T_INF_COLUMN);
                k  = tail ? NUM_COL_POS - 1 : inf_idx / T_INF_COLUMN;    // column position
                c  = tail ? -1 : inf_idx % T_INF_COLUMN;                 // cycle in the column
                kc = k;                                                  // columns k of every group / PE
                if (sel_BL !== col_pattern(kc)) col_err++;
                // Column-mux select: one-hot k, and mux input j of ADC g of PE pe
                // selected exactly when its column pe*64 + g*16 + j is on sel_BL
                if (sel_COL_MUX !== NUM_COL_POS'(1) << kc) adc_sel_err++;
                for (int grp = 0; grp < NUM_BL / NUM_COL_POS; grp++)
                    if (sel_BL[grp*NUM_COL_POS +: NUM_COL_POS] !== sel_COL_MUX) adc_bl_err++;
                if (tail) begin
                    if (sel_WL !== plane_of(ACT_WIDTH - 1)) plane_err++;
                end else if (c < WIN_CYC_PER_COL) begin                  // plane window
                    b = (ACT_WIDTH - 1) - c / TINF;                      // MSB first
                    if (sel_WL !== plane_of(b)) begin
                        plane_err++;
                        if (plane_err <= 4)
                            $display("  [col %0d plane %0d cyc %0d] sel_WL mismatch", k, b, c);
                    end
                    win_cyc++;
                end
                // start in the first cycle after each plane window (also
                // across the column switch and in the tail); dsa_clear with
                // the first start of each column (the DSA loads it)
                if (dsa_clear !== (!tail && c == TINF)) dsa_clear_ctx_err++;
                if (start !== (tail || (c % TINF == 0 && (c >= TINF || k != 0)))) start_ctx_err++;
                inf_idx++;
            end else begin
                if (dsa_clear) dsa_clear_ctx_err++;
                if (start)     start_ctx_err++;
                if (!dut.ctrl_busy && sel_WL !== '0) lane_idle_err++;
            end
            // column position moves only between columns, by +1
            if (dut.ctrl_col_sel !== col_q) begin
                col_changes++;
                if (dut.ctrl_col_sel !== col_q + 1'b1 && dut.ctrl_col_sel !== '0) col_hold_err++;
                col_q = dut.ctrl_col_sel;
            end
            if (act_start) begin
                act_start_cnt++;
                t_act_start = cyc;
                // one cycle after the 8th tree result of the column (checked
                // before this cycle's updates: the next column's first result
                // and dsa_clear come in this same cycle)
                if (!(tv_in_col == ACT_WIDTH && t_act_start - t_last_tv == 1)) act_start_ctx_err++;
            end
            if (dsa_clear) tv_in_col = 0;
            if (start) begin
                if (start_cnt == 0) t_first_start = cyc;
                start_cnt++;
            end
            if (tree_result_valid[0]) begin
                tv_cnt++;
                tv_in_col++;
                t_last_tv = cyc;
            end
        end

        // PISO: record the stream while it runs
        if (dut.piso_running && piso_n < OUTPUT_BITS) begin
            piso_bits[OUTPUT_BITS - 1 - piso_n] = piso_out;
            piso_n++;
        end
    end

    task automatic clear_inf_monitor();
        dsa_clear_cnt = 0; act_start_cnt = 0; compute_done_cnt = 0; inf_start_cnt = 0;
        start_cnt = 0; tv_cnt = 0; t_first_inf = 0; inf_idx = 0; win_cyc = 0;
        plane_err = 0; col_err = 0; lane_idle_err = 0; adc_sel_err = 0; adc_bl_err = 0;
        dsa_clear_ctx_err = 0; inf_start_ctx_err = 0; act_start_ctx_err = 0;
        start_ctx_err = 0; col_hold_err = 0; col_changes = 0; col_q = '0;
        tv_in_col = 0; inf_pulses = 0; inf_pw_err = 0;
    endtask

    // Checks common to every inference (T8, T10)
    task automatic check_inference(input string tag);
        check(inf_start_cnt == 1 && inf_start_ctx_err == 0,
              $sformatf("%s: inf_start once, at acceptance of pixel 255", tag));
        check(inf_pulses == 1 && inf_pw_err == 0 && inf_idx == T_INF_MODE,
              $sformatf("%s: mode INF held for the whole sweep: one run of %0d cycles (16 x %0d + 1)", tag,
                        inf_idx, T_INF_COLUMN));
        check(win_cyc == NUM_COL_POS * WIN_CYC_PER_COL,
              $sformatf("%s: %0d plane-window cycles = 16 columns x 8 planes x %0d", tag, win_cyc, TINF));
        check(col_err == 0,      $sformatf("%s: sel_BL = columns k, 16+k, 32+k, 48+k of every PE for column k", tag));
        check(adc_sel_err == 0,  $sformatf("%s: sel_COL_MUX = one-hot k for column k (0,16,32,48 -> 1,17,33,49 -> ...)", tag));
        check(adc_bl_err == 0,   $sformatf("%s: sel_COL_MUX = every 16-column group of sel_BL (column-mux input = active BL)", tag));
        check(plane_err == 0,    $sformatf("%s: sel_WL = planes b7..b0 per column, row k = that bit of word k", tag));
        check(col_hold_err == 0 && col_changes == NUM_COL_POS,
              $sformatf("%s: column position advanced 0 -> 15 in steps of 1 (%0d changes incl. return to 0)", tag, col_changes));
        check(lane_idle_err == 0, $sformatf("%s: sel_WL = 0 outside the inference", tag));
        check(dsa_clear_cnt == NUM_COL_POS && dsa_clear_ctx_err == 0,
              $sformatf("%s: dsa_clear %0d times, each with the first start of a column (DSA load)", tag, dsa_clear_cnt));
        check(start_cnt == STEPS_PER_INF && start_ctx_err == 0,
              $sformatf("%s: start %0d times, each in the first cycle after a plane window", tag, start_cnt));
        check(t_first_start - t_first_inf == INF_TREE_START_CYC,
              $sformatf("%s: first start %0d cycles after the first plane (= window %0d)", tag,
                        t_first_start - t_first_inf, TINF));
        check(tv_cnt == STEPS_PER_INF, $sformatf("%s: %0d tree results", tag, tv_cnt));
        check(act_start_cnt == NUM_COL_POS && act_start_ctx_err == 0,
              $sformatf("%s: act_start %0d times, each 1 cycle after the 8th tree result of its column", tag,
                        act_start_cnt));
        check(compute_done_cnt == 1, $sformatf("%s: compute_done once", tag));
        // S_COMPUTE = T_INF_PRE lane-preload cycle(s) + 16 columns; measured from the first INF pulse
        check(t_compute_done - t_first_inf == T_INF_COMPUTE - T_INF_PRE - 1,
              $sformatf("%s: column sweep + tail %0d cycles (16 x %0d + %0d = %0d, after %0d preload)", tag,
                        t_compute_done - t_first_inf + 1, T_INF_COLUMN, T_INF_TAIL, T_INF_COMPUTE - T_INF_PRE, T_INF_PRE));
        check(dut.result_reg === exp_out,
              $sformatf("%s: output buffer = independent reference for all %0d outputs", tag, NUM_OUTPUTS));
        if (dut.result_reg !== exp_out) begin
            int nbad;
            nbad = 0;
            for (int o = 0; o < NUM_OUTPUTS; o++)
                if (dut.result_reg[o*8 +: 8] !== exp_out[o*8 +: 8]) begin
                    if (nbad < 6) $display("    out[%0d] = %0d expected %0d", o, dut.result_reg[o*8 +: 8], exp_out[o*8 +: 8]);
                    nbad++;
                end
            $display("    %0d outputs differ", nbad);
        end
    endtask

    //--------------------------------------------------------------------------
    // Host SPI model: 35-bit frame {host_data[31:0], host_cmd[2:0]}, MSB first,
    // data changes while sclk is low, DUT samples on sclk rising edge.
    //--------------------------------------------------------------------------
    // MISO bits are sampled on every sclk rising edge (SPI mode 0) into miso_rx.
    logic [WORD_WIDTH+2:0] miso_rx;

    task automatic spi_send(input logic [WORD_WIDTH-1:0] data, input logic [2:0] cmd);
        logic [WORD_WIDTH+2:0] frame;
        frame = {data, cmd};
        csn = 0;
        #(SCLK_HALF);
        for (int b = WORD_WIDTH + 2; b >= 0; b--) begin
            mosi = frame[b];
            #(SCLK_HALF); sclk = 1;
            miso_rx[b] = miso;              // host samples MISO on the rising edge
            #(SCLK_HALF); sclk = 0;
        end
        #(SCLK_HALF);
        csn  = 1;
        mosi = 0;
        #(4 * SCLK_HALF);
    endtask

    // Send only the first nbits of a frame, then release csn (aborted frame)
    task automatic spi_send_partial(input logic [WORD_WIDTH-1:0] data, input logic [2:0] cmd,
                                    input int nbits);
        logic [WORD_WIDTH+2:0] frame;
        frame = {data, cmd};
        csn = 0;
        #(SCLK_HALF);
        for (int b = WORD_WIDTH + 2; b > WORD_WIDTH + 2 - nbits; b--) begin
            mosi = frame[b];
            #(SCLK_HALF); sclk = 1;
            #(SCLK_HALF); sclk = 0;
        end
        #(SCLK_HALF);
        csn  = 1;
        mosi = 0;
        #(4 * SCLK_HALF);
    endtask

    // Read the 2048-bit inference result: 65 HIZ frames, the payload of frame
    // i selects the word returned by frame i+1 (frame 0 only selects word 0).
    logic [OUTPUT_BITS-1:0] rd_result;
    logic [2:0]             rd_status;

    task automatic read_result();
        spi_send(build_host_ann_word(8'd0, '0), CMD_HIZ);          // select word 0
        for (int k = 0; k < RESULT_WORDS; k++) begin
            spi_send(build_host_ann_word(8'((k + 1) % RESULT_WORDS), '0), CMD_HIZ);
            rd_result[k*WORD_WIDTH +: WORD_WIDTH] = miso_rx[WORD_WIDTH+2:3];
            rd_status = miso_rx[2:0];
        end
    endtask

    // Wait until one more controller operation has completed since ops0
    // (counted by the monitor, so a short op that ends during spi_send is not missed)
    task automatic wait_op_done(input string what, input int ops0);
        int t;
        t = 0;
        while (ops_done == ops0 && t < 20000) begin @(posedge clk); t++; end
        check(ops_done == ops0 + 1, {what, ": controller ran and returned to idle"});
        repeat (5) @(posedge clk);
    endtask

    task automatic idle_cycles(input int n);
        repeat (n) @(posedge clk);
    endtask

    // Backdoor: random 4-bit weights in every cell (65,536 cells - programming
    // them over SPI would take far too long); the old contents are restored
    // after T10 so the later PROG/READ/ERASE tests see their own cells.
    task automatic load_random_weights(input int seed);
        int s;
        s = seed;
        for (int i = 0; i < TOTAL_WEIGHT_LOCATIONS; i++) begin
            yf_save[i] = yf_cell[i];
            yf_cell[i] = ANN_WEIGHT_WIDTH'($urandom(s));
            s = s * 1103515245 + 12345 + i;
        end
    endtask

    task automatic restore_weights();
        for (int i = 0; i < TOTAL_WEIGHT_LOCATIONS; i++) yf_cell[i] = yf_save[i];
    endtask

    //--------------------------------------------------------------------------
    // Stimulus
    //--------------------------------------------------------------------------
    ann_addr_t a1, a2, a3, a_inf;
    int beats0, frames0, p0, r0, e0, i0, ops0, pp0, ep0;
    int busy_seen = 0;
    always @(posedge clk) if (dut.ctrl_busy) busy_seen++;

    initial begin
        $display("==============================================================");
        $display(" nemo_top_wrapper <-> ann_controller integration test");
        $display(" Geometry: %0d PE x %0d SA x %0dx%0d, input vector %0d",
                 NUM_PE, NUM_SA, SA_ROWS, SA_COLS, INPUT_VECTOR_LEN);
        $display(" Inference: %0d column positions x %0d planes (MSB first), %0d compute cycles",
                 NUM_COL_POS, ACT_WIDTH, T_INF_COMPUTE);
        $display("==============================================================");

        a1    = pack_ann_addr(2'd3, 4'd15, 4'd15, 6'd63);
        a2    = pack_ann_addr(2'd1, 4'd2,  4'd5,  6'd7);
        a_inf = pack_ann_addr(2'd2, 4'd0,  4'd0,  6'd0);

        rst_n = 0;
        idle_cycles(10);
        rst_n = 1;
        idle_cycles(10);

        //---------------------------------------------------------------- T1
        $display("\n[T1] Idle after reset");
        check(pulses === P_HIZ,       "pulses (s2 s1 s0) = HIZ in idle");
        check(sel_WL === '0,          "sel_WL = 0 in idle");
        check(sel_BL === '0,          "sel_BL = 0 in idle");
        check(!dut.ctrl_busy,         "controller not busy");
        check(dsa_clear === 0 && start === 0 && act_start === 0, "datapath strobes low");

        //---------------------------------------------------------------- T2
        $display("\n[T2] PROG over SPI: PE3 SA15 ROW15 COL63, pulse_num = 10 (addr 0x%04h)", a1);
        beats0 = ctrl_beats; frames0 = host_frames; p0 = prog_cyc; r0 = read_cyc;
        pp0 = prog_pulses; pw_err = 0; gap_err = 0;
        exp_addr = a1; watch_prog = 1;
        prog_sel_err = 0;
        ops0 = ops_done;
        pulse_num = 8'd10; pulse_width = 8'(TPROG);
        spi_send(build_host_pulse_word(pulse_num, pulse_width, a1), CMD_PROG);
        wait_op_done("PROG #1", ops0);
        watch_prog = 0;
        check(host_frames - frames0 == 1, "exactly one host frame received");
        check(ctrl_beats  - beats0  == 1, "exactly one controller beat (no repeats)");
        check(prog_pulses - pp0 == 10,    $sformatf("%0d PROG pulses (pulse_num = 10)", prog_pulses - pp0));
        check(prog_cyc - p0 == 10 * TPROG && pw_err == 0,
              $sformatf("each PROG pulse %0d cycles = pulse_width field (%0d PROG cycles)", TPROG, prog_cyc - p0));
        check(gap_err == 0,               $sformatf("%0d HIZ cycle(s) between PROG pulses", PULSE_GAP));
        check(read_cyc == r0,             "no READ pulses: PROG has no verify step");
        check(prog_sel_err == 0,          "during PROG only sel_WL[255] (SA15 ROW15) and sel_BL[255] (PE3 COL63)");
        check(yf_cell[a1] == 4'hA,           $sformatf("mock yf_cell[0x%04h] = 0x%0h (expected 0xA)", a1, yf_cell[a1]));

        //---------------------------------------------------------------- T3
        $display("\n[T3] PROG over SPI: PE 1, SA 2, ROW 5, COL 7, pulse_num = 3 (addr 0x%04h)", a2);
        beats0 = ctrl_beats; pp0 = prog_pulses;
        exp_addr = a2; watch_prog = 1;
        prog_sel_err = 0;
        ops0 = ops_done;
        pulse_num = 8'd3;
        spi_send(build_host_pulse_word(pulse_num, pulse_width, a2), CMD_PROG);
        wait_op_done("PROG #2", ops0);
        watch_prog = 0;
        check(ctrl_beats - beats0 == 1,   "exactly one controller beat");
        check(prog_pulses - pp0 == 3,     $sformatf("%0d PROG pulses (pulse_num = 3)", prog_pulses - pp0));
        check(prog_sel_err == 0,          "during PROG only sel_WL[37] (SA 2, ROW 5) and sel_BL[71] (PE 1, COL 7)");
        check(yf_cell[a2] == 4'h3,           $sformatf("mock yf_cell[0x%04h] = 0x%0h (expected 0x3)", a2, yf_cell[a2]));
        check(yf_cell[a1] == 4'hA,           "first cell unchanged");

        //---------------------------------------------------------------- T4
        $display("\n[T4] READ-compare over SPI at addr 0x%04h, expected 0xA", a1);
        beats0 = ctrl_beats; r0 = read_cyc;
        ops0 = ops_done;
        last_read_addr = '1; last_read_data = '0;
        spi_send(build_host_ann_word(8'h0A, a1), CMD_READ);
        wait_op_done("READ", ops0);
        check(last_read_addr === a1, $sformatf("READ addressed 0x%04h on the core bus", last_read_addr));
        check(last_read_data === 4'hA, $sformatf("mock ADC returned 0x%0h for that cell (expected 0xA)", last_read_data));
        check(ctrl_beats - beats0 == 1,   "exactly one controller beat");
        check(read_cyc - r0 == 1,
              $sformatf("READ mode %0d cycle(s): ends with op_done (already high)", read_cyc - r0));
        check(dut.ctrl_read_match === 1'b1, "read_match = 1 (cell 0xA = expected 0xA)");

        //---------------------------------------------------------------- T4b
        $display("\n[T4b] READ holds mode READ until op_done (core answers 30 cycles late)");
        r0 = read_cyc; ops0 = ops_done;
        op_done_en = 0;
        fork
            spi_send(build_host_ann_word(8'h03, a2), CMD_READ);
            begin
                wait (pulses === P_READ);
                idle_cycles(30);
                check(pulses === P_READ && dut.ctrl_busy, "after 30 cycles without op_done: still READ");
                #1ns op_done_en = 1;
            end
        join
        wait_op_done("READ with late op_done", ops0);
        check(read_cyc - r0 == 31, $sformatf("READ mode %0d cycles (30 waiting + 1 with op_done)", read_cyc - r0));
        check(dut.ctrl_read_match === 1'b1 && dut.ctrl_read_data === 4'h3 && !dut.ctrl_op_timeout,
              "weight sampled with op_done: 0x3, match, no timeout");

        //---------------------------------------------------------------- T5
        $display("\n[T5] ERASE over SPI at addr 0x%04h, pulse_num = 15", a1);
        beats0 = ctrl_beats; e0 = erase_cyc; ep0 = erase_pulses; pw_err = 0; gap_err = 0;
        ops0 = ops_done;
        pulse_num = 8'd15; pulse_width = 8'(TERASE);
        spi_send(build_host_pulse_word(pulse_num, pulse_width, a1), CMD_ERASE);
        wait_op_done("ERASE", ops0);
        check(ctrl_beats - beats0 == 1,   "exactly one controller beat");
        check(erase_pulses - ep0 == 15,   $sformatf("%0d ERASE pulses (pulse_num = 15)", erase_pulses - ep0));
        check(erase_cyc - e0 == 15 * TERASE && pw_err == 0 && gap_err == 0,
              $sformatf("each ERASE pulse %0d cycles = pulse_width field, %0d-cycle gaps", TERASE, PULSE_GAP));
        check(yf_cell[a1] == 4'h0,           "erased cell = 0");
        check(yf_cell[a2] == 4'h3,           "other cell untouched (0x3)");

        //---------------------------------------------------------------- T5b
        $display("\n[T5b] PROG / ERASE with pulse_num = 0 or pulse_width = 0 are ignored");
        beats0 = ctrl_beats; ops0 = ops_done; p0 = prog_cyc; e0 = erase_cyc; busy_seen = 0;
        pulse_num = 8'd0; pulse_width = 8'(TPROG);
        spi_send(build_host_pulse_word(pulse_num, pulse_width, a2), CMD_PROG);
        spi_send(build_host_pulse_word(pulse_num, pulse_width, a2), CMD_ERASE);
        pulse_num = 8'd2; pulse_width = 8'd0;
        spi_send(build_host_pulse_word(pulse_num, pulse_width, a2), CMD_PROG);
        spi_send(build_host_pulse_word(pulse_num, pulse_width, a2), CMD_ERASE);
        idle_cycles(100);
        check(ctrl_beats - beats0 == 4,   "all 4 frames reached the controller");
        check(ops_done == ops0 && busy_seen == 0, "controller never left idle");
        check(prog_cyc == p0 && erase_cyc == e0, "no PROG / ERASE pulses");
        check(yf_cell[a2] == 4'h3,        "cell unchanged (0x3)");

        //---------------------------------------------------------------- T5c
        $display("\n[T5c] pulse_num and pulse_width are latched when the PROG is accepted");
        ops0 = ops_done; pp0 = prog_pulses; p0 = prog_cyc; pw_err = 0; beats0 = ctrl_beats;
        // 2 x 255 cycles is longer than one SPI frame (~380 clk), so the second
        // frame replaces the host word while the first PROG is still running
        pulse_num = 8'd2; pulse_width = 8'd255;
        spi_send(build_host_pulse_word(pulse_num, pulse_width, a2), CMD_PROG);
        fork
            spi_send(build_host_pulse_word(8'd9, 8'd1, a2), CMD_PROG);
            begin
                wait (ctrl_beats - beats0 == 2);
                check(dut.ctrl_busy === 1'b1 && dut.host_pulse_num === 8'd9 && dut.host_pulse_width === 8'd1,
                      "second PROG frame (9 pulses x 1) arrived while the first was running");
            end
        join
        wait_op_done("PROG with another PROG frame received while busy", ops0);
        check(prog_pulses - pp0 == 2,     $sformatf("%0d PROG pulses (latched value 2)", prog_pulses - pp0));
        check(prog_cyc - p0 == 2 * 255 && pw_err == 0,
              $sformatf("%0d PROG cycles = 2 pulses x 255 (latched pulse_width)", prog_cyc - p0));
        pulse_width = 8'(TPROG);
        check(yf_cell[a2] == 4'h5,        $sformatf("cell = 0x%0h (expected 0x5)", yf_cell[a2]));
        // restore cell 2 to 0x3 for the later tests
        ops0 = ops_done;
        pulse_num = 8'd2; pulse_width = 8'(TERASE);
        spi_send(build_host_pulse_word(pulse_num, pulse_width, a2), CMD_ERASE);
        wait_op_done("ERASE 2 pulses", ops0);
        pulse_width = 8'(TPROG);
        check(yf_cell[a2] == 4'h3,        "2 ERASE pulses: cell back to 0x3");

        //---------------------------------------------------------------- T6
        $display("\n[T6] READ frame with reserved bits != 0 is rejected");
        beats0 = ctrl_beats; frames0 = host_frames; r0 = read_cyc;
        spi_send(build_host_ann_word(8'h05, a2) | 32'h0000_0001, CMD_READ);
        idle_cycles(200);
        check(host_frames - frames0 == 1, "frame received by SPI slave");
        check(ctrl_beats - beats0 == 0,   "no controller beat (parallel_interface valid = 0)");
        check(!dut.ctrl_busy && read_cyc == r0, "no READ activity");
        check(yf_cell[a2] == 4'h3,           "cell unchanged");

        //---------------------------------------------------------------- T7
        $display("\n[T7] HIZ frame does nothing");
        beats0 = ctrl_beats; frames0 = host_frames;
        spi_send(build_host_ann_word(8'hFF, a2), CMD_HIZ);
        idle_cycles(200);
        check(host_frames - frames0 == 1, "frame received by SPI slave");
        check(ctrl_beats - beats0 == 0,   "no controller beat");
        check(pulses === P_HIZ && !dut.ctrl_busy, "controller idle");
        check(miso_rx === 35'h0, $sformatf("MISO response before any inference = 0 (got 0x%09h)", miso_rx));

        //---------------------------------------------------------------- T8
        $display("\n[T8] INF over SPI: start frame + %0d pixel frames, column sweep, MSB first", INPUT_VECTOR_LEN);
        load_random_weights(17);
        for (int k = 0; k < INPUT_VECTOR_LEN; k++) pix[k] = 8'(k * 37 + 11) ^ 8'h5A;
        compute_reference();
        beats0 = ctrl_beats; frames0 = host_frames; i0 = inf_cyc; ops0 = ops_done;
        clear_inf_monitor();
        watch_inf = 1;

        spi_send(build_host_ann_word(8'h00, a_inf), CMD_INF);         // start beat
        for (int k = 0; k < INPUT_VECTOR_LEN; k++)
            spi_send(build_host_ann_word(pix[k], a_inf), CMD_INF);    // pixel beats
        check(miso_rx[1] === 1'b1 && miso_rx[0] === 1'b0,
              $sformatf("MISO status during collection: busy=1 valid=0 (got busy=%0b valid=%0b)",
                        miso_rx[1], miso_rx[0]));
        wait_op_done("INF", ops0);
        idle_cycles(20);
        watch_inf = 0;

        check(host_frames - frames0 == INPUT_VECTOR_LEN + 1,
              $sformatf("%0d frames received", host_frames - frames0));
        check(ctrl_beats - beats0 == INPUT_VECTOR_LEN + 1,
              $sformatf("%0d controller beats (1 start + %0d pixels)", ctrl_beats - beats0, INPUT_VECTOR_LEN));
        begin
            int buf_err;
            buf_err = 0;
            for (int k = 0; k < INPUT_VECTOR_LEN; k++)
                if (dut.u_input_buffer.buffer_reg[k] !== pix[k]) buf_err++;
            check(buf_err == 0, $sformatf("all %0d input-buffer entries hold their pixel (%0d errors)",
                                          INPUT_VECTOR_LEN, buf_err));
        end
        check(inf_cyc - i0 == T_INF_MODE,
              $sformatf("mode INF for %0d cycles (expected %0d)", inf_cyc - i0, T_INF_MODE));
        check_inference("INF #1");
        check(!dut.ctrl_busy,             "controller back to idle");

        //---------------------------------------------------------------- T9
        $display("\n[T9] irq, MISO readback of the 256 outputs (64 words), PISO stream");
        idle_cycles(50);
        check(irq_cnt == 1, $sformatf("irq raised once after the inference (%0d)", irq_cnt));
        idle_cycles(500);
        check(irq === 1'b1, "irq is a level: still high 500 cycles later (not yet read)");
        spi_send(build_host_ann_word(8'h01, '0), CMD_HIZ); // returns word 0, selects word 1
        check(irq === 1'b0, "irq cleared by the read frame");
        check(miso_rx === {exp_out[31:0], 3'b001},
              $sformatf("word 0 = 0x%08h status %03b (expected 0x%08h / 001)",
                        miso_rx[34:3], miso_rx[2:0], exp_out[31:0]));
        read_result();
        check(rd_result === exp_out, "full 2048-bit result over MISO = reference");
        check(piso_n == OUTPUT_BITS && piso_bits === exp_out,
              $sformatf("PISO streamed %0d bits = output buffer, byte 255 bit 7 first", piso_n));
        check(rd_status === 3'b001, "status error=0 busy=0 valid=1");
        read_result();
        check(rd_result === exp_out, "second read returns the same result (sticky)");
        check(!dut.ctrl_busy, "read frames do not start a controller operation");

        //---------------------------------------------------------------- T10
        $display("\n[T10] Second INF: new pixels, the new 256 outputs replace the old ones");
        prev_out = exp_out;
        for (int k = 0; k < INPUT_VECTOR_LEN; k++) pix[k] = (k == INPUT_VECTOR_LEN - 1) ? 8'hFF : 8'(k);
        compute_reference();
        check(exp_out !== prev_out, "reference changes with the new pixels");
        ops0 = ops_done; rv_clear_ok = 0; rv_clear_bad = 0;
        clear_inf_monitor();
        watch_inf = 1;
        spi_send(build_host_ann_word(8'h00, a_inf), CMD_INF);
        for (int k = 0; k < INPUT_VECTOR_LEN - 1; k++)
            spi_send(build_host_ann_word(pix[k], a_inf), CMD_INF);
        piso_n = 0;
        check(miso_rx === {prev_out[31:0], 3'b011},
              "during collection MISO still returns the old result word 0 (busy=1 valid=1)");
        spi_send(build_host_ann_word(pix[INPUT_VECTOR_LEN-1], a_inf), CMD_INF);   // last pixel -> inf_start
        wait_op_done("INF #2", ops0);
        idle_cycles(20);
        watch_inf = 0;
        check(rv_clear_ok == 1 && rv_clear_bad == 0, "result_valid cleared by inf_start");
        check_inference("INF #2");
        idle_cycles(50);
        check(irq_cnt == 2 && irq === 1'b1, "irq raised (level) for the second inference");
        read_result();
        check(irq === 1'b0, "irq cleared by the read frames");
        check(rd_result === exp_out && rd_status === 3'b001,
              $sformatf("MISO returns the new 2048-bit result, status %03b", rd_status));
        restore_weights();

        //---------------------------------------------------------------- T11
        $display("\n[T11] SPI frame aborted after 20 bits, then a normal PROG frame");
        a3 = pack_ann_addr(2'd0, 4'd9, 4'd3, 6'd42);
        beats0 = ctrl_beats; frames0 = host_frames;
        spi_send_partial(build_host_ann_word(8'h0F, a2), CMD_ERASE, 20);
        idle_cycles(100);
        check(host_frames == frames0 && ctrl_beats == beats0, "aborted frame produced no beat");
        ops0 = ops_done;
        pulse_num = 8'd6;
        spi_send(build_host_pulse_word(pulse_num, pulse_width, a3), CMD_PROG);
        wait_op_done("PROG after abort", ops0);
        check(host_frames - frames0 == 1 && ctrl_beats - beats0 == 1,
              "next frame received as exactly one beat (bit counter realigned)");
        check(yf_cell[a3] == 4'h6, $sformatf("cell[0x%04h] = 0x%0h (expected 0x6)", a3, yf_cell[a3]));
        check(yf_cell[a2] == 4'h3, "cell named in the aborted ERASE frame untouched");

        //---------------------------------------------------------------- T12
        $display("\n[T12] Host program-and-verify: PROG n pulses, READ-compare (match bit)");
        // cell 2 holds 0x3; 6 more pulses -> 0x9, verified by READ-compare
        ops0 = ops_done; r0 = read_cyc;
        pulse_num = 8'd6;
        spi_send(build_host_pulse_word(pulse_num, pulse_width, a2), CMD_PROG);
        wait_op_done("PROG 6 pulses", ops0);
        check(read_cyc == r0, "PROG did not read the cell (no verify step)");
        ops0 = ops_done;
        spi_send(build_host_ann_word(8'h09, a2), CMD_READ);             // expected 0x9
        wait_op_done("READ-compare, expected 0x9", ops0);
        spi_send(build_host_ann_word(8'h00, '0), CMD_HIZ);
        check(miso_rx === {1'b1, 7'h00, a2, 8'h09, 3'b001},
              $sformatf("response: match=%0b data=0x%02h (expected match=1 / 0x09)", miso_rx[34], miso_rx[10:3]));
        ops0 = ops_done;
        spi_send(build_host_ann_word(8'h0B, a2), CMD_READ);             // expected 0xB: wrong
        wait_op_done("READ-compare, expected 0xB", ops0);
        spi_send(build_host_ann_word(8'h00, '0), CMD_HIZ);
        check(miso_rx === {1'b0, 7'h00, a2, 8'h09, 3'b001},
              $sformatf("response: match=%0b data=0x%02h (expected match=0 / 0x09)", miso_rx[34], miso_rx[10:3]));
        ops0 = ops_done;
        spi_send(build_host_ann_word(8'hF9, a2), CMD_READ);             // high nibble ignored
        wait_op_done("READ-compare, payload 0xF9", ops0);
        spi_send(build_host_ann_word(8'h00, '0), CMD_HIZ);
        check(miso_rx[34] === 1'b1, "compare uses payload[3:0] only (0xF9 matches 0x9)");
        // stuck cell: PROG completes normally (no retries / no erase); the
        // READ-compare reports the mismatch, the error bit stays 0
        a_stuck = pack_ann_addr(2'd2, 4'd7, 4'd12, 6'd5);
        stuck_en = 1;
        ops0 = ops_done; e0 = erase_cyc; pp0 = prog_pulses;
        pulse_num = 8'd7;
        spi_send(build_host_pulse_word(pulse_num, pulse_width, a_stuck), CMD_PROG);
        wait_op_done("PROG on stuck cell", ops0);
        check(prog_pulses - pp0 == 7 && erase_cyc == e0, "stuck cell: 7 PROG pulses, no ERASE, no retry");
        ops0 = ops_done;
        spi_send(build_host_ann_word(8'h07, a_stuck), CMD_READ);
        wait_op_done("READ-compare on stuck cell", ops0);
        spi_send(build_host_ann_word(8'h00, '0), CMD_HIZ);
        check(miso_rx[34] === 1'b0 && miso_rx[10:3] === 8'h00 && miso_rx[2] === 1'b0,
              $sformatf("stuck cell: match=%0b data=0x%02h error=%0b (expected 0 / 0x00 / 0)",
                        miso_rx[34], miso_rx[10:3], miso_rx[2]));
        stuck_en = 0;

        //---------------------------------------------------------------- T13
        $display("\n[T13] Reset asserted in the middle of a PROG");
        ops0 = ops_done;
        pulse_num = 8'd6;
        fork
            spi_send(build_host_pulse_word(pulse_num, pulse_width, a3), CMD_PROG);
            begin
                wait (dut.ctrl_busy === 1'b1);
                idle_cycles(3);
                #2ns rst_n = 0;               // asynchronous assertion
                #1ns;
                check(dut.rst_n_clk === 1'b0, "rst_n_clk asserted immediately (async)");
                idle_cycles(4);
                #2ns rst_n = 1;               // release between clock edges
                @(posedge clk); #1ns;
                check(dut.rst_n_clk === 1'b0, "rst_n_clk still low 1 clk after release");
                @(posedge clk); #1ns;
                check(dut.rst_n_clk === 1'b1, "rst_n_clk released on the 2nd clk edge (synchronised)");
            end
        join
        idle_cycles(20);
        check(!dut.ctrl_busy && pulses === P_HIZ && irq === 1'b0, "after reset: controller idle, irq low");
        spi_send(build_host_ann_word(8'h00, '0), CMD_HIZ);
        check(miso_rx === 35'h0, "after reset: MISO result/status cleared");
        // the interrupted PROG may have applied some pulses: erase fully, then program 12
        ops0 = ops_done;
        pulse_num = 8'd15;
        spi_send(build_host_pulse_word(pulse_num, pulse_width, a3), CMD_ERASE);
        wait_op_done("ERASE after reset", ops0);
        ops0 = ops_done;
        pulse_num = 8'd12;
        spi_send(build_host_pulse_word(pulse_num, pulse_width, a3), CMD_PROG);
        wait_op_done("PROG after reset", ops0);
        check(yf_cell[a3] == 4'hC, "ERASE + PROG(12) after reset works (cell = 0xC)");

        //---------------------------------------------------------------- T14
        $display("\n[T14] READ result returned on MISO (cell 0x%04h holds 0xC)", a3);
        ops0 = ops_done;
        spi_send(build_host_ann_word(8'h0C, a3), CMD_READ);
        wait_op_done("READ", ops0);
        spi_send(build_host_ann_word(8'h00, '0), CMD_HIZ);       // collect the READ result
        check(miso_rx === {1'b1, 7'h00, a3, 8'h0C, 3'b001},
              $sformatf("READ response: match=%0b addr=0x%04h data=0x%02h status=%03b (expected 1 / 0x%04h / 0x0C / 001)",
                        miso_rx[34], miso_rx[26:11], miso_rx[10:3], miso_rx[2:0], a3));
        spi_send(build_host_ann_word(8'h00, '0), CMD_HIZ);
        check(miso_rx === 35'h0, "following frame returns the inference result again (none since reset)");
        ops0 = ops_done;
        spi_send(build_host_ann_word(8'h00, a2), CMD_READ);
        wait_op_done("READ #2", ops0);
        spi_send(build_host_ann_word(8'h00, '0), CMD_HIZ);
        check(miso_rx[26:11] === a2 && miso_rx[10:3] === 8'h09,
              $sformatf("second READ: addr=0x%04h data=0x%02h (expected 0x%04h / 0x09)",
                        miso_rx[26:11], miso_rx[10:3], a2));

        //---------------------------------------------------------------- T15
        $display("\n[T15] Analog core never answers op_done -> watchdog after %0d cycles", OP_DONE_TO);
        op_done_en = 0;
        ops0 = ops_done; p0 = prog_cyc;
        pulse_num = 8'd1;
        spi_send(build_host_pulse_word(pulse_num, pulse_width, a3), CMD_PROG);
        wait_op_done("PROG without op_done (must terminate)", ops0);
        check(dut.ctrl_op_timeout === 1'b1, "controller op_timeout set");
        check(prog_cyc == p0, "no PROG pulses applied (stuck before PE_PULSE)");
        spi_send(build_host_ann_word(8'h00, '0), CMD_HIZ);
        check(miso_rx[2:1] === 2'b10, $sformatf("MISO error=1 busy=0 (got %02b)", miso_rx[2:1]));
        op_done_en = 1;
        ops0 = ops_done;
        spi_send(build_host_pulse_word(pulse_num, pulse_width, a3), CMD_PROG);
        wait_op_done("PROG after op_done restored", ops0);
        check(!dut.ctrl_op_timeout && yf_cell[a3] == 4'hD, "next PROG (1 pulse) works and clears the error (0xC -> 0xD)");
        op_done_en = 0;
        ops0 = ops_done; r0 = read_cyc;
        spi_send(build_host_ann_word(8'h0D, a3), CMD_READ);
        wait_op_done("READ without op_done (must terminate)", ops0);
        check(dut.ctrl_op_timeout === 1'b1, "READ watchdog: op_timeout set");
        check(read_cyc - r0 == OP_DONE_TO, $sformatf("READ mode held %0d cycles until the watchdog", read_cyc - r0));
        op_done_en = 1;

        //---------------------------------------------------------------- T16
        $display("\n[T16] Host stops after 10 pixels -> watchdog after %0d idle cycles", COLLECT_TO);
        ops0 = ops_done; i0 = inf_cyc; dsa_clear_cnt = 0;
        spi_send(build_host_ann_word(8'h00, a_inf), CMD_INF);
        for (int k = 0; k < 10; k++)
            spi_send(build_host_ann_word(8'(k), a_inf), CMD_INF);
        check(dut.ctrl_busy === 1'b1, "controller busy collecting");
        wait_op_done("abandoned INF (must terminate)", ops0);
        check(dut.ctrl_op_timeout === 1'b1, "controller op_timeout set");
        check(inf_cyc == i0 && dsa_clear_cnt == 0, "no compute phase, no dsa_clear");
        spi_send(build_host_ann_word(8'h00, '0), CMD_HIZ);
        check(miso_rx[2:1] === 2'b10, $sformatf("MISO error=1 busy=0 (got %02b)", miso_rx[2:1]));
        ops0 = ops_done;
        spi_send(build_host_ann_word(8'h00, a3), CMD_READ);
        wait_op_done("READ after INF abort", ops0);
        check(!dut.ctrl_op_timeout, "next command clears the error");

        //---------------------------------------------------------------- end
        check(ann_reset_seen == 0, "ann_reset never asserted");
        check(sel_onehot_err == 0, "PROG / ERASE / READ mode: exactly one WL and one BL selected");
        check(sel_hold_err == 0,   "selectors constant while PROG / ERASE / READ mode is on");
        check(sel_setup_err == 0,  "selectors set before PROG / ERASE / READ mode starts");
        check(sel_release_err == 0,"selectors released only after PROG / ERASE / READ mode ends");
        check(sel_idle_err == 0,   "selectors 0 while the controller is idle");
        check(adc_idle_err == 0,   "sel_COL_MUX 0 outside the inference sweep (PROG / ERASE / READ / idle)");
        check(aclk_edges == mode_cycles && mode_cycles > 0,
              $sformatf("analog_data_clk: one rising edge per non-HIZ mode cycle (%0d edges, %0d mode cycles)", aclk_edges, mode_cycles));
        check(aclk_edges_read == read_cyc && aclk_edges_prog == prog_cyc && aclk_edges_erase == erase_cyc && aclk_edges_inf == inf_cyc,
              $sformatf("analog_data_clk edges per mode: READ %0d/%0d PROG %0d/%0d ERASE %0d/%0d INF %0d/%0d",
                        aclk_edges_read, read_cyc, aclk_edges_prog, prog_cyc, aclk_edges_erase, erase_cyc, aclk_edges_inf, inf_cyc));
        check(aclk_phase_err == 0, "analog_data_clk rises at the falling edge of clk (middle of the data cycle)");
        check(aclk_hiz_err == 0,   "analog_data_clk low while the mode is HIZ");
        check(aclk_width_err == 0, "analog_data_clk pulses are a full half period (no glitches)");
        check(aclk_x_err == 0,     "analog_data_clk never X after reset");

        $display("\n==============================================================");
        $display(" SUMMARY: %0d passed, %0d failed", n_pass, n_fail);
        $display(" RESULT: %s", (n_fail == 0) ? "PASS" : "FAIL");
        $display("==============================================================");
        $finish;
    end

    // Global watchdog
    initial begin
        #40ms;
        $display("  FAIL: global timeout");
        $display(" RESULT: FAIL");
        $finish;
    end

endmodule
