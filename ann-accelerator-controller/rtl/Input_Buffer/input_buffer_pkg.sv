//------------------------------------------------------------------------------
// Input Buffer Package
//------------------------------------------------------------------------------
// Core-level input buffer (architecture drawing: "INPUT BUFFER 256x8-BIT INT8").
// One entry per global input row: entry i feeds row (i % SA_ROWS) of
// sub-array (i / SA_ROWS) in every PE.  All entries are applied in parallel,
// bit-serially, one bit-plane at a time, MSB first (b7 -> b0) for every
// column position (order chosen by the controller via bit_sel), on a
// registered 256-lane bus (1-cycle latency).
//------------------------------------------------------------------------------

package input_buffer_pkg;

    // Geometry (used internally; importers must import ann_arch_pkg themselves)
    import ann_arch_pkg::*;

    //--------------------------------------------------------------------------
    // Data Organization Constants (derived from ann_arch_pkg)
    //--------------------------------------------------------------------------
    localparam int BUFFER_SIZE       = INPUT_VECTOR_LEN;          // 256 entries
    localparam int BUFFER_ADDR_WIDTH = $clog2(BUFFER_SIZE);       // 8
    localparam int BUFFER_DATA_WIDTH = ACT_WIDTH;                 // 8 (INT8)
    localparam int BUFFER_MAX_ADDR   = BUFFER_SIZE - 1;           // 255
    localparam int BUF_BIT_SEL_WIDTH = $clog2(BUFFER_DATA_WIDTH); // 3

    //--------------------------------------------------------------------------
    // Control Signal Encodings (reg_ctrl)
    //--------------------------------------------------------------------------
    typedef enum logic [2:0] {
        CTRL_IDLE         = 3'd0,
        CTRL_DATA_LOAD    = 3'd1,  // Data load (INF input vector)
        CTRL_COMPUTE      = 3'd2   // Compute mode (drives the bit-serial lanes)
    } buffer_ctrl_t;

    //--------------------------------------------------------------------------
    // Output Data Lines (one bit-serial lane per global input row)
    //--------------------------------------------------------------------------
    localparam int NUM_DATA_LINES    = BUFFER_SIZE;  // 256 lanes
    localparam int DATA_LINE_WIDTH   = 1;            // 1 bit per lane per cycle

endpackage
