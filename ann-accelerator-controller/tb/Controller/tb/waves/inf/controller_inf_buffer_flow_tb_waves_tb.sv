`timescale 1ns/1ps

import controller_pkg::*;

module controller_inf_buffer_flow_tb_waves_tb;
    controller_inf_buffer_flow_tb u_tb();

    // Mirrors of controller_pkg pulse params (constants) for waveform viewer
    wire [31:0] pkg_PULSE_GAP        = 32'(PULSE_GAP);
    wire [31:0] pkg_TINF             = 32'(TINF);
    wire [31:0] pkg_T_INF_TAIL       = 32'(T_INF_TAIL);
    wire [31:0] pkg_T_INF_COMPUTE    = 32'(T_INF_COMPUTE);
endmodule
