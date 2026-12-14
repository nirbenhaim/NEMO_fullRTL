//------------------------------------------------------------------------------
// Input Buffer - SystemVerilog Implementation
//------------------------------------------------------------------------------
// BUFFER_SIZE (256) x BUFFER_DATA_WIDTH (8) register file.
//   - Write port : controller loads one pixel per accepted beat
//                  (CTRL_DATA_LOAD), pixel k -> entry k.
//   - data_lanes : 256-bit bus, registered (1-cycle latency).  During
//                  CTRL_COMPUTE lane i = buffer_reg[i][bit_sel]: the whole
//                  input vector is applied in parallel, one bit-plane at a
//                  time, as selected by the controller (MSB first: b7 -> b0
//                  for every column position).  Lane i drives row
//                  (i % SA_ROWS) of sub-array (i / SA_ROWS) in every PE.
//
// Clean-up (Roman's interface review, 2026-12): the byte read port buf_data,
// read_en, the 'ready' output and the is_valid_addr() check are removed.
// Nothing used them since the Rev 6 PROG flow; the buffer only stores pixels
// and drives the lanes.
//------------------------------------------------------------------------------

`include "../common/macros.svh"

import ann_arch_pkg::*;
import input_buffer_pkg::*;

module input_buffer(
    //======================================================================
    // Clock & Reset
    //======================================================================
    input  logic                          clk,
    input  logic                          rst_n,

    //======================================================================
    // Connection to Parallel Interface
    //======================================================================
    input  logic [BUFFER_DATA_WIDTH-1:0]  data_in,         // pixel byte (controller buf_data_out = parallel-interface data)

    //======================================================================
    // Connection to Controller
    //======================================================================
    input  logic [2:0]                    reg_ctrl,        // Register control
    input  logic                          buf_read_write,  // 1 = write, 0 = read
    input  logic [BUFFER_ADDR_WIDTH-1:0]  buf_reg_add,     // entry address
    input  logic [BUF_BIT_SEL_WIDTH-1:0]  bit_sel,         // Bit-plane index for the lanes, shown 1 cycle later (controller drives MSB first)

    //======================================================================
    // Output data lanes to ANN Core (1 bit per input row per cycle)
    //======================================================================
    output logic [NUM_DATA_LINES-1:0]     data_lanes
);

    //--------------------------------------------------------------------------
    // Internal Storage
    //--------------------------------------------------------------------------
    logic [BUFFER_DATA_WIDTH-1:0] buffer_reg [0:BUFFER_SIZE-1];

    // Internal control signals derived from reg_ctrl / buf_read_write
    logic                           write_en;    // Asserted for CTRL_DATA_LOAD writes
    logic                           compute_en;  // Asserted for CTRL_COMPUTE reads (drives lanes)
    logic [BUFFER_ADDR_WIDTH-1:0]   addr;        // Current buffer address (= buf_reg_add)

    //--------------------------------------------------------------------------
    // Control Signal Decoding
    //--------------------------------------------------------------------------
    assign write_en   = buf_read_write && (reg_ctrl == CTRL_DATA_LOAD);
    assign compute_en = ~buf_read_write && (reg_ctrl == CTRL_COMPUTE);
    assign addr       = buf_reg_add;

    //--------------------------------------------------------------------------
    // Write Path: Store data from parallel interface
    //--------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            // Initialize all buffer locations to zero
            for (int i = 0; i < BUFFER_SIZE; i++) begin
                buffer_reg[i] <= '0;
            end
        end else begin
            // Write data to buffer when write is enabled
            if (write_en) begin
                buffer_reg[addr] <= data_in;
            end
        end
    end

    //--------------------------------------------------------------------------
    // Read Path: data_lanes = bit 'bit_sel' of every entry (bit-serial; order set by the controller)
    //--------------------------------------------------------------------------
    // 256-bit lane bus, one bit per word: lane i drives row i in every PE.
    // Registered (one flop per lane) so the long row wires into the analog
    // array see clean edges, not the glitches of the 256 x 8:1 bit mux.
    // Latency: data_lanes shows the plane selected by bit_sel in the PREVIOUS
    // cycle; the controller drives bit_sel one cycle ahead to compensate.
    // Only driven in CTRL_COMPUTE, so the array rows stay quiet outside the
    // inference; the lanes return to 0 one cycle after leaving CTRL_COMPUTE
    // (i.e. still show the last plane in the controller's S_RESULT cycle).
    //--------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            data_lanes <= '0;
        else
            for (int i = 0; i < NUM_DATA_LINES; i++)
                data_lanes[i] <= compute_en ? buffer_reg[i][bit_sel] : 1'b0;
    end

endmodule
