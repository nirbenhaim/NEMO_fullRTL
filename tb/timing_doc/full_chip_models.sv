//------------------------------------------------------------------------------
// full_chip_models.sv  (simulation only)
//------------------------------------------------------------------------------
// Models used by the full-RTL testbench (full_chip_tb.sv):
//
//   full_yflash_array_model : behavioral stand-in for the analog core
//                             (4 PEs x 16 SAs x 16 rows x 64 columns of 4-bit
//                             Y-Flash cells, the 16:1 column muxes and the
//                             7-bit ADCs). SA_macro in Digital RTL has ports
//                             only, so this model replaces it.
//   full_pe_digital         : one PE of the digital datapath as drawn in
//                             Drawing_16x64_SA: the 16 SAs of the PE are
//                             shared by 4 chains tree -> DSA -> act_sat;
//                             chain g sums ADC g of all 16 SAs. Uses the
//                             Digital RTL modules unchanged.
//   BUF_X2_18_SVT_WTN       : empty-logic model of the Tower buffer cell used
//                             in dsa.sv (the PDK model is under NDA).
//
// Array model behaviour (assumptions, see the doc's open questions):
//   cell index        = {PE[1:0], SA[3:0], ROW[3:0], COL[5:0]} (ann_arch_pkg)
//   PROG pulse        : the selected cell +1 (saturates at 15), on the
//                       pulse's first cycle
//   ERASE pulse       : the selected cell -1 (saturates at 0)
//   selected cell     : the one set bit of sel_WL (SA*16+ROW) and of sel_BL
//                       (PE*64+COL)
//   weight_read_data  : the selected cell
//   ADC (INF only)    : at every rising clk edge while pulses = INF, ADC g of
//                       SA s in PE pe converts column c = 16g + k, where k is
//                       the one set bit of sel_COL_MUX, if sel_BL[pe*64 + c]
//                       is also set:
//                         code = min( sum_r yf[pe,s,r,c] * sel_WL[s*16+r], 127 )
//                       otherwise code = 0. The code is held until the next
//                       INF edge, so the tree can sample it one cycle later.
//------------------------------------------------------------------------------

`timescale 1ns/1ps

module BUF_X2_18_SVT_WTN (input A, output Q);
    assign Q = A;
endmodule

module full_yflash_array_model
    import ann_arch_pkg::*;
(
    input  logic                         clk,
    input  logic [NUM_WL-1:0]            sel_WL,
    input  logic [NUM_BL-1:0]            sel_BL,
    input  logic [NUM_COL_POS-1:0]       sel_COL_MUX,
    input  logic [2:0]                   pulses,
    output logic [ANN_WEIGHT_WIDTH-1:0]  weight_read_data,
    // ADC codes, code of (pe, sa, g) at bits ((pe*16 + sa)*4 + g)*7 +: 7
    output logic [NUM_PE*NUM_SA*ADCS_PER_SA*7-1:0] adc_codes
);
    localparam logic [2:0] M_PROG = 3'b010, M_ERASE = 3'b011, M_INF = 3'b100;

    logic [ANN_WEIGHT_WIDTH-1:0] yf [0:TOTAL_WEIGHT_LOCATIONS-1];
    initial begin
        for (int i = 0; i < TOTAL_WEIGHT_LOCATIONS; i++) yf[i] = '0;
        adc_codes = '0;
    end

    function automatic int idx(input int pe, input int sa, input int row, input int col);
        return (pe << 14) | (sa << 10) | (row << 6) | col;
    endfunction

    function automatic int lsb(input logic [NUM_WL-1:0] v);
        for (int i = 0; i < NUM_WL; i++) if (v[i]) return i;
        return -1;
    endfunction

    // selected cell (PROG / ERASE / READ)
    int wl_i, bl_i, sel_idx;
    always_comb begin
        wl_i = lsb(sel_WL);
        bl_i = lsb(sel_BL);
        if (wl_i < 0 || bl_i < 0) sel_idx = -1;
        else sel_idx = idx(bl_i / SA_COLS, wl_i / SA_ROWS, wl_i % SA_ROWS, bl_i % SA_COLS);
    end
    assign weight_read_data = (sel_idx < 0) ? '0 : yf[sel_idx];

    int adc_clip_cnt = 0;       // ADC codes clipped at 127 (statistics for the doc)
    int adc_conv_cnt = 0;       // ADC conversions with the column connected
    logic [2:0] pulses_q = '0;

    always @(posedge clk) begin
        if (sel_idx >= 0) begin
            if (pulses == M_PROG && pulses_q != M_PROG && yf[sel_idx] != '1)
                yf[sel_idx] <= yf[sel_idx] + 1'b1;
            if (pulses == M_ERASE && pulses_q != M_ERASE && yf[sel_idx] != '0)
                yf[sel_idx] <= yf[sel_idx] - 1'b1;
        end
        pulses_q <= pulses;

        if (pulses == M_INF) begin
            int k;
            k = ($countones(sel_COL_MUX) == 1) ? lsb(NUM_WL'(sel_COL_MUX)) : -1;
            for (int pe = 0; pe < NUM_PE; pe++)
                for (int sa = 0; sa < NUM_SA; sa++)
                    for (int g = 0; g < ADCS_PER_SA; g++) begin
                        int c, p;
                        p = 0;
                        if (k >= 0) begin
                            c = g * COL_MUX_RATIO + k;
                            if (sel_BL[pe * SA_COLS + c]) begin
                                for (int r = 0; r < SA_ROWS; r++)
                                    if (sel_WL[sa * SA_ROWS + r]) p += int'(yf[idx(pe, sa, r, c)]);
                                adc_conv_cnt++;
                                if (p > 127) begin p = 127; adc_clip_cnt++; end
                            end
                        end
                        adc_codes[((pe * NUM_SA + sa) * ADCS_PER_SA + g) * 7 +: 7] <= 7'(p);
                    end
        end
    end
endmodule

module full_pe_digital
    import ann_arch_pkg::*;
(
    input  logic                         clk,
    input  logic                         reset,       // active high, as in sa_to_adder_tree_wrapper
    input  logic                         start,
    input  logic                         dsa_clear,
    input  logic                         act_start,
    input  logic [NUM_SA*ADCS_PER_SA*7-1:0] adc,      // code of (sa, g) at (sa*4 + g)*7
    output logic [ADCS_PER_SA-1:0]       out_valid,
    output logic [ADCS_PER_SA*11-1:0]    sum,
    output logic [ADCS_PER_SA*ACC_WIDTH-1:0] acc_out,
    output logic [ADCS_PER_SA*ACT_WIDTH-1:0] act_out,
    output logic [ADCS_PER_SA-1:0]       act_valid
);
    for (genvar g = 0; g < ADCS_PER_SA; g++) begin : GEN_CHAIN
        logic [6:0] t [NUM_SA];
        for (genvar s = 0; s < NUM_SA; s++) begin : GEN_TAP
            assign t[s] = adc[(s * ADCS_PER_SA + g) * 7 +: 7];
        end
        logic [10:0] vec_unused;

        addr_tree_Nir_flow u_addr_tree (
            .clk(clk), .rst_n(~reset), .start(start),
            .SA_OUT0(t[0]),   .SA_OUT1(t[1]),   .SA_OUT2(t[2]),   .SA_OUT3(t[3]),
            .SA_OUT4(t[4]),   .SA_OUT5(t[5]),   .SA_OUT6(t[6]),   .SA_OUT7(t[7]),
            .SA_OUT8(t[8]),   .SA_OUT9(t[9]),   .SA_OUT10(t[10]), .SA_OUT11(t[11]),
            .SA_OUT12(t[12]), .SA_OUT13(t[13]), .SA_OUT14(t[14]), .SA_OUT15(t[15]),
            .out_valid(out_valid[g]), .sum(sum[g*11 +: 11])
        );

        dsa u_dsa (
            .clk(clk), .rst_n(~(reset | dsa_clear)),       // as in sa_to_adder_tree_wrapper
            .tree_result_valid(out_valid[g]), .vec_in(sum[g*11 +: 11]),
            .acc_out(acc_out[g*ACC_WIDTH +: ACC_WIDTH]), .vec_out(vec_unused)
        );

        act_sat u_act_sat (
            .clk(clk), .rst_n(~reset), .act_start(act_start),
            .acc_in(acc_out[g*ACC_WIDTH +: ACC_WIDTH]),
            .act_out(act_out[g*ACT_WIDTH +: ACT_WIDTH]), .act_valid(act_valid[g])
        );
    end
endmodule

// Full chip for simulation: wrapper (pads) + array model + 4 digital PEs
module full_nemo_chip
    import ann_arch_pkg::*;
    import controller_pkg::*;
(
    input  logic clk, rst_n,
    input  logic [PULSE_NUM_WIDTH-1:0]   pulse_num,
    input  logic [PULSE_WIDTH_WIDTH-1:0] pulse_width,
    input  logic sclk, mosi, csn, scan_en,
    output logic miso, irq, piso_out,
    input  logic op_done                 // analog handshake, driven by the testbench
);
    logic                         ann_reset, analog_data_clk;
    logic [NUM_WL-1:0]            sel_WL;
    logic [NUM_BL-1:0]            sel_BL;
    logic [NUM_COL_POS-1:0]       sel_COL_MUX;
    logic [2:0]                   pulses;
    logic [ANN_WEIGHT_WIDTH-1:0]  weight_read_data;
    logic                         dsa_clear, start, act_start;
    logic [NUM_TREES-1:0]         tree_result_valid, act_valid;
    logic [NUM_TREES*ACC_WIDTH-1:0] acc_out;
    logic [NUM_TREES*ACT_WIDTH-1:0] act_out;
    logic [NUM_TREES*11-1:0]      tree_sum;
    logic [NUM_PE*NUM_SA*ADCS_PER_SA*7-1:0] adc_codes;
    logic                         dig_reset;

    nemo_top_wrapper u_wrapper (
        .clk(clk), .rst_n(rst_n), .pulse_num(pulse_num), .pulse_width(pulse_width),
        .sclk(sclk), .mosi(mosi), .miso(miso), .csn(csn),
        .irq(irq), .scan_en(scan_en), .piso_out(piso_out),
        .dft0_buff(), .dft1_buff(),
        .ann_reset(ann_reset), .sel_WL(sel_WL), .sel_BL(sel_BL), .sel_COL_MUX(sel_COL_MUX),
        .pulses(pulses), .analog_data_clk(analog_data_clk),
        .op_done(op_done), .weight_read_data(weight_read_data),
        .dsa_clear(dsa_clear), .start(start), .act_start(act_start),
        .host_pe_addr(), .host_col_addr(),
        .tree_result_valid(tree_result_valid), .acc_out(acc_out),
        .act_valid(act_valid), .act_out(act_out)
    );

    full_yflash_array_model u_array (
        .clk(clk), .sel_WL(sel_WL), .sel_BL(sel_BL), .sel_COL_MUX(sel_COL_MUX),
        .pulses(pulses), .weight_read_data(weight_read_data), .adc_codes(adc_codes)
    );

    // digital reset: chip reset or the wrapper's core reset (assumption)
    assign dig_reset = ~rst_n | ann_reset;

    // tree t = pe*4 + g feeds wrapper channel t
    for (genvar pe = 0; pe < NUM_PE; pe++) begin : GEN_PE
        full_pe_digital u_pe (
            .clk(clk), .reset(dig_reset), .start(start), .dsa_clear(dsa_clear), .act_start(act_start),
            .adc(adc_codes[pe*NUM_SA*ADCS_PER_SA*7 +: NUM_SA*ADCS_PER_SA*7]),
            .out_valid(tree_result_valid[pe*ADCS_PER_SA +: ADCS_PER_SA]),
            .sum(tree_sum[pe*ADCS_PER_SA*11 +: ADCS_PER_SA*11]),
            .acc_out(acc_out[pe*ADCS_PER_SA*ACC_WIDTH +: ADCS_PER_SA*ACC_WIDTH]),
            .act_out(act_out[pe*ADCS_PER_SA*ACT_WIDTH +: ADCS_PER_SA*ACT_WIDTH]),
            .act_valid(act_valid[pe*ADCS_PER_SA +: ADCS_PER_SA])
        );
    end
endmodule
