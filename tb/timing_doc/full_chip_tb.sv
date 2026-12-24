//------------------------------------------------------------------------------
// full_chip_tb.sv
//------------------------------------------------------------------------------
// Full-RTL scenario for the document "NEMO full RTL: modes, datapath and
// simulation". The DUT is full_nemo_chip (full_chip_models.sv):
//   nemo_top_wrapper (parallel interface, input buffer, controller)  - RTL
//   4 x full_pe_digital = 16 x {addr_tree_Nir_flow, dsa, act_sat}    - RTL
//   full_yflash_array_model (cells, column muxes, ADCs)             - model
// The testbench drives only the chip pads (SPI; pulse_num / pulse_width are
// fields of the PROG / ERASE frames) and the analog handshake op_done.
//
// Scenario:
//   0. Backdoor weights "A": for output o = PE*64 + COL, one cell of weight 1
//      on word line o (SA = o/16, ROW = o%16) in that column, so with
//      pixel p = p each output equals its own index.
//   1. PROG  PE 1, SA 2, ROW 5, COL 7: 3 pulses of 5 cycles  -> cell 0 -> 3
//   2. ERASE same cell: 2 pulses of 2 cycles                   -> cell 3 -> 1
//   3. READ  same cell, expected weight 1                       -> match
//   4. INF 1: pixel p = p. Output 71 (PE 1, COL 7) also gets 1 x pixel 37.
//      Results read back over SPI (65 HIZ frames).
//   5. Backdoor set "B": pseudo-random weights (1 cell in 64 non-zero,
//      value 1..15), every cell of PE 3 / SA 15 = 15 (forces ADC clipping),
//      pseudo-random 4-bit pixels (0..15); INF 2; results read back.
//
// Outputs (tb/timing_doc/out_full/):
//   trace.csv            one line per traced clk cycle (sampled at the
//                        falling edge): pads, controller, selectors, array
//                        model, the datapath of tree 4 (PE 1, ADC/tree 0)
//   inf<N>_weights.hex   the 65,536 cells at the start of INF N
//   inf<N>_pixels.hex    the 256 pixels of INF N
//   inf<N>_results.hex   output buffer (result_reg) and SPI read-back
//   stats.txt            counters from the array model
//------------------------------------------------------------------------------

`timescale 1ns/1ps

import ann_arch_pkg::*;
import parallel_interface_pkg::*;
import controller_pkg::*;

module full_chip_tb;

    localparam time CLK_HALF  = 5ns;
    localparam time SCLK_HALF = 50ns;
    localparam int  D_SETUP   = 2;     // op_done in the 2nd PE_SELECT cycle
    localparam int  D_ACK     = 2;     // op_done in the 2nd PE_WAIT_ACK cycle
    localparam int  D_READ    = 4;     // op_done in the 4th READ cycle
    localparam int  PROBE_PE  = 1;     // traced tree: PE 1, ADC / tree 0 (wrapper channel 4)
    localparam int  PROBE_G   = 0;
    localparam int  PROBE_T   = PROBE_PE * ADCS_PER_SA + PROBE_G;
    localparam string OUTD    = "tb/timing_doc/out_full/";

    logic clk = 0, rst_n = 0, sclk = 0, mosi = 0, csn = 1, scan_en = 0;
    logic [PULSE_NUM_WIDTH-1:0]   pulse_num   = '0;   // sent in the PROG / ERASE frames
    logic [PULSE_WIDTH_WIDTH-1:0] pulse_width = '0;
    logic miso, irq, piso_out;
    logic op_done = 0;

    always #(CLK_HALF) clk = ~clk;

    full_nemo_chip dut (
        .clk(clk), .rst_n(rst_n),
        .sclk(sclk), .mosi(mosi), .csn(csn), .scan_en(scan_en),
        .miso(miso), .irq(irq), .piso_out(piso_out), .op_done(op_done)
    );

    // shorthand
    `define W  dut.u_wrapper
    `define C  dut.u_wrapper.u_ann_controller
    `define A  dut.u_array

    //--------------------------------------------------------------------------
    // Analog handshake (assumption, same as the wrapper-level timing doc):
    // op_done is a 1-cycle pulse in the D-th cycle of each wait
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
    // Host SPI (mode 0, MSB first); MISO sampled on each sclk rise
    //--------------------------------------------------------------------------
    logic [WORD_WIDTH+2:0] miso_rx;
    bit                    trace_on = 0;     // write trace lines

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

    // 65 HIZ frames: frame i selects result word i, frame i+1 returns it
    logic [OUTPUT_BITS-1:0] rd_result;
    task automatic read_result();
        spi_send(build_host_ann_word(8'd0, '0), CMD_HIZ);
        for (int k = 0; k < OUTPUT_BITS / WORD_WIDTH; k++) begin
            spi_send(build_host_ann_word(8'((k + 1) % (OUTPUT_BITS / WORD_WIDTH)), '0), CMD_HIZ);
            if (k == 1) trace_on = 0;                               // trace the first frames only
            rd_result[k*WORD_WIDTH +: WORD_WIDTH] = miso_rx[WORD_WIDTH+2:3];
        end
    endtask

    //--------------------------------------------------------------------------
    // Data sets
    //--------------------------------------------------------------------------
    logic [7:0] pix [INPUT_VECTOR_LEN];

    function automatic int cidx(input int pe, input int sa, input int row, input int col);
        return (pe << 14) | (sa << 10) | (row << 6) | col;
    endfunction

    task automatic load_weights_A();
        for (int i = 0; i < TOTAL_WEIGHT_LOCATIONS; i++) `A.yf[i] = '0;
        for (int pe = 0; pe < NUM_PE; pe++)
            for (int col = 0; col < SA_COLS; col++) begin
                int o;
                o = pe * SA_COLS + col;                       // output index = word line
                `A.yf[cidx(pe, o / SA_ROWS, o % SA_ROWS, col)] = 4'd1;
            end
    endtask

    task automatic load_set_B();
        int unsigned s;
        s = 32'h1234_5678;
        for (int i = 0; i < TOTAL_WEIGHT_LOCATIONS; i++) begin
            s = s * 1664525 + 1013904223;                     // LCG, reproduced in the doc script
            `A.yf[i] = ((s >> 24) % 64 == 0) ? 4'(1 + (s >> 8) % 15) : 4'd0;
        end
        // PE 3, SA 15: every cell 15, so its ADCs clip at 127
        for (int r = 0; r < SA_ROWS; r++)
            for (int c = 0; c < SA_COLS; c++) `A.yf[cidx(3, 15, r, c)] = 4'd15;
        for (int p = 0; p < INPUT_VECTOR_LEN; p++) begin
            s = s * 1664525 + 1013904223;
            pix[p] = 8'((s >> 16) % 16);
        end
    endtask

    task automatic dump_inputs(input int n);
        int f;
        f = $fopen($sformatf("%sinf%0d_weights.hex", OUTD, n), "w");
        for (int i = 0; i < TOTAL_WEIGHT_LOCATIONS; i++) $fdisplay(f, "%0h", `A.yf[i]);
        $fclose(f);
        f = $fopen($sformatf("%sinf%0d_pixels.hex", OUTD, n), "w");
        for (int p = 0; p < INPUT_VECTOR_LEN; p++) $fdisplay(f, "%02h", pix[p]);
        $fclose(f);
    endtask

    task automatic dump_results(input int n);
        int f;
        f = $fopen($sformatf("%sinf%0d_results.hex", OUTD, n), "w");
        for (int o = 0; o < NUM_OUTPUTS; o++)
            $fdisplay(f, "%02h %02h", `W.result_reg[o*8 +: 8], rd_result[o*8 +: 8]);
        $fclose(f);
    endtask

    task automatic run_inf();
        spi_send(build_host_ann_word(8'h00, '0), CMD_INF);         // start frame
        for (int p = 0; p < INPUT_VECTOR_LEN; p++) begin
            if (p == INPUT_VECTOR_LEN - 2) trace_on = 1;            // trace from pixel 254
            spi_send(build_host_ann_word(pix[p], '0), CMD_INF);
        end
        wait_idle();
        repeat (10) @(posedge clk);
    endtask

    //--------------------------------------------------------------------------
    // Trace (falling edge = values held during the cycle)
    //--------------------------------------------------------------------------
    int  fd = 0, cyc = 0;
    string phase = "reset";
    ann_addr_t a_cell;

    function automatic int lsb_idx(input logic [NUM_WL-1:0] v);
        for (int i = 0; i < NUM_WL; i++) if (v[i]) return i;
        return -1;
    endfunction

    function automatic int wl_plane();
        logic [NUM_WL-1:0] p;
        if (`W.sel_WL == '0) return -1;
        for (int b = 0; b < 8; b++) begin
            for (int k = 0; k < NUM_WL; k++) p[k] = pix[k][b];
            if (`W.sel_WL == p) return b;
        end
        return -2;
    endfunction

    function automatic int bl_colpos();
        logic [NUM_BL-1:0] v;
        for (int k = 0; k < NUM_COL_POS; k++) begin
            v = '0;
            for (int i = k; i < NUM_BL; i += NUM_COL_POS) v[i] = 1'b1;
            if (`W.sel_BL == v) return k;
        end
        return -1;
    endfunction

    function automatic int adc(input int pe, input int sa, input int g);
        return int'(dut.adc_codes[((pe * NUM_SA + sa) * ADCS_PER_SA + g) * 7 +: 7]);
    endfunction

    always @(posedge clk) cyc++;

    always @(negedge clk) begin
        #1;
        if (fd && trace_on)
            $fdisplay(fd, "%0d,%s,%0d,%0d,%0d,%0d,%0d,%08h,%0d,%0d,%0d,%0d,%s,%s,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%04h,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d",
                cyc, phase, csn, sclk, mosi,
                `W.host_valid, `W.host_cmd, `W.host_data, `W.ctrl_valid, `W.host_pulse_num, `W.host_pulse_width, op_done,
                `C.state.name(), `C.pe_state.name(), `C.pe_left, `W.pulses, dut.analog_data_clk,
                $countones(`W.sel_WL), lsb_idx(`W.sel_WL), wl_plane(),
                $countones(`W.sel_BL), lsb_idx(`W.sel_BL), bl_colpos(), `W.sel_COL_MUX,
                `A.yf[a_cell], `W.weight_read_data,
                `W.ctrl_read_done, `W.ctrl_read_data, `W.ctrl_read_match, `W.ctrl_busy, irq,
                `W.start, `W.dsa_clear, `W.act_start,
                adc(PROBE_PE, 2, PROBE_G), adc(PROBE_PE, 4, PROBE_G), adc(PROBE_PE, 0, PROBE_G),
                adc(PROBE_PE, 15, PROBE_G),
                dut.tree_result_valid[PROBE_T], dut.tree_sum[PROBE_T*11 +: 11],
                dut.acc_out[PROBE_T*ACC_WIDTH +: ACC_WIDTH],
                dut.act_valid[PROBE_T], dut.act_out[PROBE_T*ACT_WIDTH +: ACT_WIDTH],
                `W.cols_captured, `W.result_valid, `C.compute_done, `W.ctrl_inf_start, `C.pixel_cnt,
                `W.ctrl_col_sel, `W.result_reg[(PROBE_PE*64 + 7)*8 +: 8], `W.result_reg[(PROBE_PE*64)*8 +: 8]);
    end

    // Input data logs: every accepted host frame, and the selectors on every
    // cycle of INF compute (sel_WL carries the bit-planes of the pixels).
    int ffr = 0, fsel = 0;
    always @(negedge clk) begin
        #1;
        if (ffr && `W.host_valid)
            $fdisplay(ffr, "%0d,%s,%0d,%08h,%0d", cyc, phase, `W.host_cmd, `W.host_data, `W.ctrl_valid);
        if (fsel && (`W.sel_WL != '0 || `W.sel_BL != '0) && `C.state.name() == "S_COMPUTE")
            $fdisplay(fsel, "%0d,%s,%0d,%0d,%064h,%064h,%04h", cyc, phase, `W.pulses, wl_plane(),
                      `W.sel_WL, `W.sel_BL, `W.sel_COL_MUX);
    end

    //--------------------------------------------------------------------------
    // Scenario
    //--------------------------------------------------------------------------
    int clip0, conv0, clip1, conv1, clip2, conv2;
    initial begin
        int f;
        fd = $fopen({OUTD, "trace.csv"}, "w");
        if (!fd) $fatal(1, "cannot open %strace.csv (create the folder)", OUTD);
        $fdisplay(fd, "cyc,phase,csn,sclk,mosi,host_valid,host_cmd,host_data,ctrl_valid,pulse_num,pulse_width,op_done,state,pe_state,pe_left,pulses,aclk,wl_cnt,wl_idx,wl_plane,bl_cnt,bl_idx,bl_colpos,sel_col_mux,cell_w,weight_read_data,read_done,read_data,read_match,busy,irq,start,dsa_clear,act_start,adc_sa2,adc_sa4,adc_sa0,adc_sa15,tree_v,tree_sum,acc,act_v,act_out,cols_captured,result_valid,compute_done,inf_start,pixel_cnt,col_sel,res71,res64");
        ffr = $fopen({OUTD, "frames.csv"}, "w");
        $fdisplay(ffr, "cyc,phase,host_cmd,host_data,ctrl_valid");
        fsel = $fopen({OUTD, "inf_selectors.csv"}, "w");
        $fdisplay(fsel, "cyc,phase,pulses,wl_plane,sel_wl,sel_bl,sel_col_mux");

        a_cell = pack_ann_addr(2'd1, 4'd2, 4'd5, 6'd7);
        for (int p = 0; p < INPUT_VECTOR_LEN; p++) pix[p] = 8'(p);
        repeat (5) @(posedge clk);
        rst_n = 1;
        repeat (10) @(posedge clk);
        load_weights_A();

        trace_on = 1;
        phase = "prog";  pulse_num = 8'd3; pulse_width = 8'd5;
        spi_send(build_host_pulse_word(pulse_num, pulse_width, a_cell), CMD_PROG);
        wait_idle();
        phase = "erase"; pulse_num = 8'd2; pulse_width = 8'd2;
        spi_send(build_host_pulse_word(pulse_num, pulse_width, a_cell), CMD_ERASE);
        wait_idle();
        phase = "read";
        spi_send(build_host_ann_word(8'h01, a_cell), CMD_READ);
        wait_idle();
        trace_on = 0;

        phase = "inf1";
        dump_inputs(1);
        clip0 = `A.adc_clip_cnt; conv0 = `A.adc_conv_cnt;
        run_inf();
        clip1 = `A.adc_clip_cnt - clip0; conv1 = `A.adc_conv_cnt - conv0;
        clip0 = `A.adc_clip_cnt; conv0 = `A.adc_conv_cnt;
        phase = "rd1";
        read_result();
        trace_on = 0;
        dump_results(1);

        phase = "inf2";
        load_set_B();
        dump_inputs(2);
        run_inf();
        clip2 = `A.adc_clip_cnt - clip0; conv2 = `A.adc_conv_cnt - conv0;
        phase = "rd2";
        read_result();
        trace_on = 0;
        dump_results(2);

        f = $fopen({OUTD, "stats.txt"}, "w");
        $fdisplay(f, "inf1_adc_conversions %0d", conv1);
        $fdisplay(f, "inf1_adc_clipped %0d", clip1);
        $fdisplay(f, "inf2_adc_conversions %0d", conv2);
        $fdisplay(f, "inf2_adc_clipped %0d", clip2);
        $fdisplay(f, "cycles %0d", cyc);
        $fclose(f);
        $fclose(fd);
        $fclose(ffr);
        $fclose(fsel);
        fd = 0; ffr = 0; fsel = 0;
        $display("FULL CHIP TRACE DONE: %0d cycles", cyc);
        $finish;
    end

endmodule
