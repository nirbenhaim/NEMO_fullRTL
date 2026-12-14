`timescale 1ns/1ps

import controller_pkg::*;

module controller_inf_buffer_flow_tb_waves_tb;
    controller_inf_buffer_flow_tb u_tb();

    // Mirrors of controller_pkg pulse params (constants) for waveform viewer
    wire [31:0] pkg_TPROG            = 32'(TPROG);
    wire [31:0] pkg_TERASE           = 32'(TERASE);
    wire [31:0] pkg_TINF             = 32'(TINF);
    wire [31:0] pkg_T_COL_BND        = 32'(T_COL_BND);
    wire [31:0] pkg_T_INF_COMPUTE    = 32'(T_INF_COMPUTE);
endmodule
