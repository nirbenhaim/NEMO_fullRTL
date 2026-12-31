//------------------------------------------------------------------------------
// Controller Package
//------------------------------------------------------------------------------


package controller_pkg;

    //--------------------------------------------------------------------------
    // Geometry / word format and command types (used internally; importers must
    // import ann_arch_pkg and parallel_interface_pkg themselves)
    //--------------------------------------------------------------------------
    import ann_arch_pkg::*;
    import parallel_interface_pkg::*;

    //--------------------------------------------------------------------------
    // Controller FSM States
    //--------------------------------------------------------------------------
    // (Rev 6: S_RESET and S_VERIFY removed; the remaining codes are unchanged.
    //  PROG has no verify step - verification is a host READ-compare.)
    typedef enum logic [3:0] {
        S_IDLE          = 4'd0,  // Idle state
        S_PROGRAM       = 4'd2,  // Program one cell: pulse_num PROG pulses
        S_ERASE         = 4'd4,  // Erase one cell:   pulse_num ERASE pulses
        S_READ          = 4'd5,  // Read one cell until op_done (+ compare with the expected weight)
        S_COLLECT_DATA  = 4'd6,  // Collect data for inference (INF command)
        S_COMPUTE       = 4'd7,  // Inference computation phase
        S_RESULT        = 4'd8   // Output classification results
    } controller_state_t;

    //--------------------------------------------------------------------------
    // ANN Architecture
    //--------------------------------------------------------------------------
    // NUM_PE / NUM_SA / SA_ROWS / SA_COLS, the packed weight-address layout
    // {PE, SA, ROW, COL} and the 32-bit word format live in ann_arch_pkg
    // (rtl/common/ann_arch_pkg.sv) so the controller, parallel interface, input
    // buffer and nemo_top_wrapper all share one definition.
    //--------------------------------------------------------------------------

    //--------------------------------------------------------------------------
    // External PROG/ERASE pulse count (Rev 6)
    //--------------------------------------------------------------------------
    // The number of PROG/ERASE pulses comes from the host frame
    // (host_data[31:24]) on pulse_num[PULSE_NUM_WIDTH-1:0], latched when the command is
    // accepted.  0 = no pulse: the command is ignored (completes at once).
    localparam int PULSE_NUM_WIDTH = 8;   // 1..255 pulses

    // PROG/ERASE pulse width (2026-12-15): also from the host frame
    // (host_data[7:0]), pulse_width[PULSE_WIDTH_WIDTH-1:0] in clk cycles, shared by PROG
    // and ERASE and latched with the command like pulse_num.  0 = command
    // ignored.  Replaces the TPROG / TERASE parameters.
    localparam int PULSE_WIDTH_WIDTH = 8; // 1..255 cycles (25.5 us at 10 MHz)

    //--------------------------------------------------------------------------
    // Watchdog timeouts (clk cycles) – defaults for ann_controller parameters
    //--------------------------------------------------------------------------
    // OP_DONE : max wait for the analog core's op_done in PROG/ERASE handshakes
    // COLLECT : max gap between two pixel beats while collecting an INF vector
    localparam int DEFAULT_OP_DONE_TIMEOUT = 4096;      // ~41 us @ 100 MHz
    localparam int DEFAULT_COLLECT_TIMEOUT = 1 << 20;   // ~10.5 ms @ 100 MHz

    //--------------------------------------------------------------------------
    // Default Parameters
    //--------------------------------------------------------------------------
    localparam int DEFAULT_ADDR_WIDTH   = WEIGHT_ADDR_WIDTH;  // 16: packed {PE,SA,ROW,COL}
    localparam int DEFAULT_WEIGHT_WIDTH = ANN_WEIGHT_WIDTH;   // 4

    //--------------------------------------------------------------------------
    // Cell mode encoding on 'pulses' = analog s2 s1 s0 (Rev 8)
    //--------------------------------------------------------------------------
    // Same codes as the host command (cmd_t).  'pulses' is the controller's
    // timed version of the command: it combines the command with the pulse
    // timing, and drives the s0/s1/s2 mode inputs of every WL / BL mux
    // (pulses[0] = s0, pulses[1] = s1, pulses[2] = s2), common to all cells.
    //   PROG / ERASE : pulse_num pulses of pulse_width cycles, PULSE_GAP HIZ
    //                  cycles between them
    //   READ         : constant READ from the cycle after the selectors are set
    //                  until op_done
    //   INF          : constant INF for the whole column x bit-plane sweep
    //   HIZ otherwise (selector values do not matter in HIZ)
    typedef enum logic [2:0] {
        PULSE_MODE_HIZ   = 3'b000,
        PULSE_MODE_READ  = 3'b001,
        PULSE_MODE_PROG  = 3'b010,
        PULSE_MODE_ERASE = 3'b011,
        PULSE_MODE_INF   = 3'b100
    } pulse_mode_t;

    //--------------------------------------------------------------------------
    // PROG / ERASE pulse parameters
    //--------------------------------------------------------------------------
    // Pulse count N = external pulse_num (Rev 6), pulse width W = external
    // pulse_width (2026-12-15; TPROG / TERASE parameters removed).  Train
    // length = N*W + (N-1)*PULSE_GAP.  Rev 8: READ ends on op_done, so TREAD /
    // PULSE_NUM_READ are removed.
    localparam int PULSE_GAP       = 1;  // HIZ cycles between PROG / ERASE pulses

    //--------------------------------------------------------------------------
    // Inference schedule (S_COMPUTE), Rev 8: pipelined bit-steps
    //--------------------------------------------------------------------------
    // Source: NEMO CS-IMC Architecture Brief Rev. 1.0, §6.2-6.3, MSB first
    // (2026-11-18): for column position k = 0..15 the column selectors hold
    // column k (sel_BL bits PE*64 + g*16 + k) while the 8 bit-planes b7..b0
    // are applied on sel_WL; then the columns advance to k+1.  The DSA
    // accumulates acc = (acc << 1) + tree.
    //
    // Mode = INF for the whole sweep (no HIZ gaps).  Each plane is held on the
    // rows for TINF = 1 cycle: one ADC conversion takes ONE clock cycle
    // (correction 2026-12-14, was 8).  The adder tree takes one more cycle:
    // it samples the ADC codes in the cycle after the conversion, while the
    // next plane is already converting (the ADC holds the code of plane s
    // through cycle s+1, see OPEN_QUESTIONS O2):
    //   bit-step s (s = 0..7) : cycle s, plane 7-s on sel_WL (ADC converts)
    //   tree_start of plane s : cycle s+1 (adder tree, registers on the falling
    //                           edge; the DSA adds it at the rising edge
    //                           ending cycle s+1)
    // 8-cycle columns, back to back (2026-12-31): the digital chain of column
    // k (tree of b0, last DSA step, activation, output-buffer write) runs in
    // parallel with the conversions of column k+1, so the column selectors
    // hold each column for exactly 8 cycles (k -> k+1 at cycle 8(k+1)).  The
    // DSA starts each column with a LOAD (acc <= tree sum, dsa_clear together
    // with the column's first tree result), in the same edge where act_sat
    // takes column k's final acc.
    // After the last column a short tail lets the chain finish (mode INF only
    // in its first cycle, when the tree samples b0 of column 15):
    //   tree (1) + DSA step (1) -> act_sat (1) -> output-buffer write (1) = 4
    // All counts are clk cycles of the 10-20 MHz core clock (brief §4.1).
    localparam int TINF            = 1;   // plane hold = ADC conversion (clock cycles; was 8)
    localparam int T_INF_TREE      = 1;   // adder-tree sample, start -> DSA step
    localparam int T_INF_SHIFT     = 1;   // DSA shift-and-add (last plane)
    localparam int T_INF_ACT       = 1;   // act_sat register
    localparam int T_INF_STORE     = 1;   // output-buffer write (irq the cycle after)
    localparam int T_INF_TAIL      = T_INF_TREE + T_INF_SHIFT +
                                     T_INF_ACT + T_INF_STORE;            // 4
    // Registered input lanes (input_buffer data_lanes, 1-cycle latency): the
    // controller drives bit_sel one cycle ahead of the array.
    //   - S_COMPUTE starts with T_INF_PRE preload cycle(s) that load b7 of
    //     column 0 into the lane register (mode still HIZ, column selectors
    //     already set).
    //   - The next plane is selected in the LAST cycle of a bit-step, so the
    //     rows change exactly at the window boundary.
    localparam int T_INF_PRE       = 1;   // lane-register preload

    // Total cycles for a burst train: N*T + (N-1)*G (returns 0 if N < 1)
    function automatic int pulse_train_total(input int T, input int N, input int G);
        int t_safe;
        t_safe = (T < 1) ? 1 : T;
        if (N < 1)
            return 0;
        return N * t_safe + (N - 1) * G;
    endfunction

    // Inference schedule lengths for the default parameters (the controller
    // derives its own from its TINF parameter)
    localparam int INF_TREE_START_CYC = TINF;                            // 1: first tree_start after the first conversion
    localparam int T_INF_STEP      = TINF;                               // 1
    localparam int T_INF_COLUMN    = ACT_WIDTH * T_INF_STEP;             // 8 (was 18 with a 10-cycle boundary)
    localparam int T_INF_COMPUTE   = T_INF_PRE + NUM_COL_POS * T_INF_COLUMN
                                   + T_INF_TAIL;                         // 133 (was 289)
    localparam int T_INF_MODE      = NUM_COL_POS * T_INF_COLUMN + 1;     // 129: mode = INF (128 conversions
                                                                         //  + the tree sample of the last one; was 288)

    //--------------------------------------------------------------------------
    // PROG / ERASE sequence sub-states (Rev 6: one sub-FSM shared by both;
    // only the pulse code and the pulse width differ)
    //--------------------------------------------------------------------------
    typedef enum logic [2:0] {
        PE_HIZ,
        PE_SELECT,       // wait op_done (core/setup) before PE_PULSE
        PE_PULSE,        // pulse_num pulses of pulse_width cycles
        PE_WAIT_ACK,     // after the last pulse, wait op_done before PE_COMPLETE
        PE_COMPLETE
    } pe_state_t;

    //--------------------------------------------------------------------------
    // Address Parsing Function for Direct Address Interface
    //--------------------------------------------------------------------------
    // Split the packed parallel-interface address into binary fields.
    // Layout (ann_arch_pkg): {PE[15:14], SA[13:10], ROW[9:6], COL[5:0]}
    // (PE 0-3, SA 0-15, ROW 0-15, COL 0-63, counted from 0)
    function automatic void parse_ann_address(
        input  logic [WEIGHT_ADDR_WIDTH-1:0] address,
        output logic [PE_ID_WIDTH-1:0]       pe_id,
        output logic [SA_ID_WIDTH-1:0]       sa_id,
        output logic [ROW_ID_WIDTH-1:0]      row_id,
        output logic [COL_ID_WIDTH-1:0]      col_id
    );
        pe_id  = get_pe_id(address);
        sa_id  = get_sa_id(address);
        row_id = get_row_id(address);
        col_id = get_col_id(address);
    endfunction

endpackage
