//------------------------------------------------------------------------------
// nemo_timing_scenario_tb.sv
//------------------------------------------------------------------------------
// Scenario testbench for the mode / timing document ("NEMO wrapper and
// controller: modes and timing").  Drives nemo_top_wrapper at its pads with
// one command of each mode, in this order:
//
//   1. PROG  PE 1, SA 2, ROW 5, COL 7, pulse_num = 3, pulse_width = 5
//   2. ERASE same cell,          pulse_num = 2, pulse_width = 2
//   3. READ  same cell, expected weight 1 (the mock cell holds 3 - 2 = 1)
//   4. INF   start frame + 256 pixel frames (pixel k = k), then the sweep
//
// Every clk cycle it writes one CSV line (tb/timing_doc/out/trace.csv) with
// the wrapper pads, the key wrapper signals, the controller inputs, the
// controller's internal state and its outputs.  run_timing_scenario.py
// checks the timing on that trace and cuts the diagram windows from it.
//
// Sampling: each line is taken at the falling edge of clk, i.e. it shows the
// values held during that cycle (registers updated at the rising edge that
// starts the cycle).  analog_data_clk is sampled twice: just after the rising
// edge (first half, must be 0) and just after the falling edge (second half,
// 1 while the mode is not HIZ).
//
// Mock analog core (op_done behaviour is an assumption, see OPEN_QUESTIONS O1):
//   op_done          : 1-cycle pulse in the D-th cycle the controller waits
//                      for it: D_SETUP in PE_SELECT, D_ACK in PE_WAIT_ACK,
//                      D_READ while mode READ is on
//   cell             : +1 per PROG pulse, -1 per ERASE pulse
//   weight_read_data : the selected cell
// Mock digital datapath (same latencies as Digital RTL addr_tree_Nir_flow /
// act_sat): tree_result_valid = start delayed half a cycle (the tree
// registers on the falling clk edge); act_valid = act_start delayed 1 cycle
// (one cycle wide).
//------------------------------------------------------------------------------

`timescale 1ns/1ps

import ann_arch_pkg::*;
import parallel_interface_pkg::*;
import controller_pkg::*;

module nemo_timing_scenario_tb;

    localparam time CLK_HALF  = 5ns;    // simulation clk 100 MHz (all timing in cycles)
    localparam time SCLK_HALF = 50ns;   // SPI sclk 10 MHz (asynchronous to clk)
    localparam int  D_SETUP   = 2;      // mock core: op_done in the 2nd PE_SELECT cycle
    localparam int  D_ACK     = 2;      // mock core: op_done in the 2nd PE_WAIT_ACK cycle
    localparam int  D_READ    = 4;      // mock core: op_done in the 4th READ cycle

    //--------------------------------------------------------------------------
    // Pads
    //--------------------------------------------------------------------------
    logic clk = 0, rst_n = 0, sclk = 0, mosi = 0, csn = 1, scan_en = 0;
    logic [PULSE_NUM_WIDTH-1:0] pulse_num = '0;          // sent in the PROG / ERASE frames
    logic [PULSE_WIDTH_WIDTH-1:0] pulse_width = '0;
    logic miso, irq, piso_out, dft0_buff, dft1_buff;

    logic                        ann_reset;
    logic [NUM_WL-1:0]           sel_WL;
    logic [NUM_BL-1:0]           sel_BL;
    logic [NUM_COL_POS-1:0]      sel_COL_MUX;
    logic [2:0]                  pulses;
    logic                        analog_data_clk;
    logic                        op_done = 0;
    logic [ANN_WEIGHT_WIDTH-1:0] weight_read_data;

    logic                           dsa_clear, start, act_start;
    logic [NUM_TREES-1:0]           tree_result_valid = '0;
    logic [NUM_TREES*ACC_WIDTH-1:0] acc_out = '0;
    logic [NUM_TREES-1:0]           act_valid = '0;
    logic [RESULT_BITS-1:0]         act_out;

    always #(CLK_HALF) clk = ~clk;

    nemo_top_wrapper dut (
        .clk(clk), .rst_n(rst_n),
        .sclk(sclk), .mosi(mosi), .miso(miso), .csn(csn),
        .irq(irq), .scan_en(scan_en), .piso_out(piso_out),
        .dft0_buff(dft0_buff), .dft1_buff(dft1_buff),
        .ann_reset(ann_reset), .sel_WL(sel_WL), .sel_BL(sel_BL), .sel_COL_MUX(sel_COL_MUX),
        .pulses(pulses), .analog_data_clk(analog_data_clk),
        .op_done(op_done), .weight_read_data(weight_read_data),
        .dsa_clear(dsa_clear), .start(start), .act_start(act_start),
        .host_pe_addr(), .host_col_addr(),
        .tree_result_valid(tree_result_valid), .acc_out(acc_out),
        .act_valid(act_valid), .act_out(act_out)
    );

    //--------------------------------------------------------------------------
    // Mock analog core
    //--------------------------------------------------------------------------
    logic [ANN_WEIGHT_WIDTH-1:0] yf [0:TOTAL_WEIGHT_LOCATIONS-1];
    initial for (int i = 0; i < TOTAL_WEIGHT_LOCATIONS; i++) yf[i] = '0;

    function automatic int lsb_idx(input logic [NUM_WL-1:0] v);
        for (int i = 0; i < NUM_WL; i++) if (v[i]) return i;
        return -1;
    endfunction

    ann_addr_t core_addr;
    always_comb begin
        int wl, bl;
        wl = lsb_idx(sel_WL);
        bl = lsb_idx(sel_BL);
        if (wl < 0) wl = 0;
        if (bl < 0) bl = 0;
        core_addr = pack_ann_addr(PE_ID_WIDTH'(bl / SA_COLS), SA_ID_WIDTH'(wl / SA_ROWS),
                                  ROW_ID_WIDTH'(wl % SA_ROWS), COL_ID_WIDTH'(bl % SA_COLS));
    end
    assign weight_read_data = yf[core_addr];

    // op_done: answer in the D-th cycle of each wait
    logic [2:0] pulses_q = '0;
    int         wcnt     = 0;      // wait cycles already seen
    always @(posedge clk) begin
        int d;
        d = 0;
        if (dut.u_ann_controller.pe_state == PE_SELECT   && dut.ctrl_busy) d = D_SETUP;
        if (dut.u_ann_controller.pe_state == PE_WAIT_ACK && dut.ctrl_busy) d = D_ACK;
        if (dut.u_ann_controller.rd_on)                                   d = D_READ;
        if (d != 0 && !op_done) begin
            op_done <= (wcnt + 1 == d - 1);
            wcnt    <= wcnt + 1;
        end else begin
            op_done <= 1'b0;
            wcnt    <= 0;
        end
        // one conductance step per pulse, on its first cycle
        if (pulses == PULSE_MODE_PROG  && pulses_q != PULSE_MODE_PROG  && yf[core_addr] != '1)
            yf[core_addr] <= yf[core_addr] + 1'b1;
        if (pulses == PULSE_MODE_ERASE && pulses_q != PULSE_MODE_ERASE && yf[core_addr] != '0)
            yf[core_addr] <= yf[core_addr] - 1'b1;
        pulses_q <= pulses;
    end

    //--------------------------------------------------------------------------
    // Mock digital datapath (latencies of addr_tree_Nir_flow / act_sat)
    //--------------------------------------------------------------------------
    always @(negedge clk) tree_result_valid <= {NUM_TREES{start}};   // tree: falling edge
    always @(posedge clk) act_valid         <= {NUM_TREES{act_start}}; // act_sat: rising edge
    always_comb for (int t = 0; t < NUM_TREES; t++) act_out[t*ACT_WIDTH +: ACT_WIDTH] = ACT_WIDTH'(t);

    //--------------------------------------------------------------------------
    // Host (SPI master at the pads)
    //--------------------------------------------------------------------------
    logic [7:0] pix [INPUT_VECTOR_LEN];
    initial for (int k = 0; k < INPUT_VECTOR_LEN; k++) pix[k] = 8'(k);

    task automatic spi_send(input logic [WORD_WIDTH-1:0] data, input logic [2:0] cmd);
        logic [WORD_WIDTH+2:0] frame;
        frame = {data, cmd};
        csn = 0;
        #(SCLK_HALF);
        for (int b = WORD_WIDTH + 2; b >= 0; b--) begin
            mosi = frame[b];
            #(SCLK_HALF); sclk = 1;
            #(SCLK_HALF); sclk = 0;
        end
        #(SCLK_HALF);
        csn  = 1;
        mosi = 0;
        #(4 * SCLK_HALF);
    endtask

    task automatic wait_idle();
        repeat (3) @(posedge clk);
        while (dut.ctrl_busy) @(posedge clk);
        repeat (12) @(posedge clk);
    endtask

    //--------------------------------------------------------------------------
    // Trace: one CSV line per clk cycle
    //--------------------------------------------------------------------------
    int fd, cyc = 0;
    string phase = "reset";
    logic aclk_first_half;

    // plane index on sel_WL during INF: b if sel_WL = bit b of every pixel,
    // -1 if sel_WL = 0, -2 otherwise
    function automatic int wl_plane();
        logic [NUM_WL-1:0] p;
        if (sel_WL == '0) return -1;
        for (int b = 0; b < 8; b++) begin
            for (int k = 0; k < NUM_WL; k++) p[k] = pix[k][b];
            if (sel_WL == p) return b;
        end
        return -2;
    endfunction

    // column position k if sel_BL = columns k, 16+k, 32+k, 48+k of every PE
    function automatic int bl_colpos();
        logic [NUM_BL-1:0] v;
        for (int k = 0; k < NUM_COL_POS; k++) begin
            v = '0;
            for (int i = k; i < NUM_BL; i += NUM_COL_POS) v[i] = 1'b1;
            if (sel_BL == v) return k;
        end
        return -1;
    endfunction

    always @(posedge clk) begin
        cyc++;
        #1 aclk_first_half = analog_data_clk;
    end

    always @(negedge clk) begin
        #1;
        if (fd)
            $fdisplay(fd, "%0d,%s,%0b,%0b,%0b,%0b,%0b,%0d,%0b,%0b,%0d,%0d,%0b,%0d,%s,%s,%0d,%0b,%0d,%0b,%0d,%0d,%0d,%0b,%0b,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%0d,%04h,%0d,%0b,%0b,%0b,%0b,%0b,%0b,%0b,%0b,%0b,%0b,%0d,%0b,%0b,%0b,%0b,%0d,%0d,%08h,%02h,%04h,%064h,%064h",
                cyc, phase,
                csn, sclk, mosi, dut.frame_done_clk, dut.host_valid, dut.host_cmd,
                dut.pi_valid_out, dut.ctrl_valid, dut.host_pulse_num, dut.host_pulse_width, op_done, weight_read_data,
                dut.u_ann_controller.state.name(), dut.u_ann_controller.pe_state.name(),
                dut.u_ann_controller.pe_left, dut.u_ann_controller.rd_go,
                dut.u_ann_controller.pixel_cnt, dut.buf_read_write, dut.buf_reg_add, dut.buf_reg_ctrl,
                dut.buf_bit_sel, dut.u_ann_controller.inf_pre, dut.u_ann_controller.inf_tail,
                dut.u_ann_controller.step_cnt, dut.u_ann_controller.inf_cyc, dut.u_ann_controller.col_cnt,
                $countones(sel_WL), lsb_idx(sel_WL), wl_plane(),
                $countones(sel_BL), lsb_idx(sel_BL), bl_colpos(),
                $countones(sel_COL_MUX), sel_COL_MUX, pulses,
                aclk_first_half, analog_data_clk,
                start, tree_result_valid[0], dsa_clear, act_start, act_valid[0],
                dut.ctrl_inf_start, dut.u_ann_controller.compute_done,
                dut.ctrl_read_done, dut.ctrl_read_data, dut.ctrl_read_match,
                dut.ctrl_busy, irq, dut.result_valid, dut.cols_captured, dut.ctrl_col_sel,
                dut.host_data, dut.pi_data_out, dut.pi_addr_out, sel_WL, sel_BL);
    end

    //--------------------------------------------------------------------------
    // Scenario
    //--------------------------------------------------------------------------
    ann_addr_t a_cell;
    initial begin
        fd = $fopen("tb/timing_doc/out/trace.csv", "w");
        if (!fd) $fatal(1, "cannot open tb/timing_doc/out/trace.csv (create the out folder)");
        $fdisplay(fd, "cyc,phase,csn,sclk,mosi,frame_done_clk,host_valid,host_cmd,pi_valid,ctrl_valid,pulse_num,pulse_width,op_done,weight_read_data,state,pe_state,pe_left,rd_go,pixel_cnt,buf_rw,buf_add,buf_ctrl,bit_sel,inf_pre,inf_tail,step_cnt,inf_cyc,col_cnt,wl_cnt,wl_idx,wl_plane,bl_cnt,bl_idx,bl_colpos,adc_cnt,sel_col_mux,pulses,aclk_h1,aclk_h2,start,tree_rv,dsa_clear,act_start,act_valid,inf_start,compute_done,read_done,read_data,read_match,busy,irq,result_valid,cols_captured,col_sel,host_data,pi_data,pi_addr,sel_wl_hex,sel_bl_hex");

        a_cell = pack_ann_addr(2'd1, 4'd2, 4'd5, 6'd7);
        repeat (5) @(posedge clk);
        rst_n = 1;
        repeat (10) @(posedge clk);

        phase = "prog";  pulse_num = 8'd3; pulse_width = 8'd5;
        spi_send(build_host_pulse_word(pulse_num, pulse_width, a_cell), CMD_PROG);
        wait_idle();

        phase = "erase"; pulse_num = 8'd2; pulse_width = 8'd2;
        spi_send(build_host_pulse_word(pulse_num, pulse_width, a_cell), CMD_ERASE);
        wait_idle();

        phase = "read";
        spi_send(build_host_ann_word(8'h01, a_cell), CMD_READ);   // expected weight 1
        wait_idle();

        phase = "inf";
        spi_send(build_host_ann_word(8'h00, '0), CMD_INF);        // start frame
        for (int k = 0; k < INPUT_VECTOR_LEN; k++)
            spi_send(build_host_ann_word(pix[k], '0), CMD_INF);   // pixel frames
        wait_idle();
        repeat (20) @(posedge clk);

        $fclose(fd);
        fd = 0;
        $display("TRACE DONE: %0d cycles", cyc);
        $finish;
    end

endmodule
