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
        S_READ          = 4'd5,  // Read one cell (+ compare with the expected weight)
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
    // The number of PROG/ERASE pulses comes from an external source (pad /
    // FPGA) on pulse_num[PULSE_NUM_WIDTH-1:0], latched when the command is
    // accepted.  0 = no pulse: the command is ignored (completes at once).
    localparam int PULSE_NUM_WIDTH = 8;   // 1..255 pulses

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
    // Pulse Mode Encoding (5 modes, 3 bits) - matches host cmd_t
    //--------------------------------------------------------------------------
    // Used for pulse output: each bit that is 1 in the mode drives a pulse
    typedef enum logic [2:0] {
        PULSE_MODE_HIZ   = 3'b000,
        PULSE_MODE_READ  = 3'b001,
        PULSE_MODE_PROG  = 3'b010,
        PULSE_MODE_ERASE = 3'b011,
        PULSE_MODE_INF   = 3'b100
    } pulse_mode_t;

    //--------------------------------------------------------------------------
    // Pulse Generator Parameters
    //--------------------------------------------------------------------------
    // T*: cycles each burst holds the active pulse mode (READ=001, PROG=010, etc.)
    // PULSE_NUM_*: number of bursts (repeats)
    // PULSE_GAP: HIZ (000) cycles between bursts (none after the last burst)
    // Total train length = N*T + max(0,N-1)*PULSE_GAP
    // PROG/ERASE: N = external pulse_num (Rev 6), so there is no PULSE_NUM_PROG
    // / PULSE_NUM_ERASE.  TPROG / TERASE are placeholders (pulse width not yet
    // defined).
    localparam int TREAD           = 2;  // Read pulse width (clock cycles)
    localparam int PULSE_NUM_READ  = 1;  // Number of read pulses
    localparam int TPROG           = 5;  // Program pulse width (placeholder)
    localparam int TERASE          = 2;  // Erase pulse width (placeholder)
    localparam int PULSE_GAP       = 1;  // Idle cycles between bursts

    //--------------------------------------------------------------------------
    // Inference schedule (S_COMPUTE)
    //--------------------------------------------------------------------------
    // Source: NEMO CS-IMC Architecture Brief Rev. 1.0, §6.2-6.3 (Fig. 3, 4,
    // Table 7), with the bit order changed to MSB first (design decision
    // 2026-11-18): for column position k = 0..15 the column mux is set to k
    // and held while the 8 bit-planes b7, b6, ..., b0 are applied; only then
    // does the mux advance to k+1.  The DSA therefore accumulates
    // acc = (acc << 1) + tree, and needs no bit index.
    //
    // One bit-step (Rev 6: a single INF pulse of TINF = 8 cycles; the array
    // settle is folded into the pulse), cycles counted from 0:
    //   0..7   INF pulse              (plane on the rows, pulses = INF)
    //   8      tree_start             (ADC codes valid -> adder tree samples)
    //   8..11  adder-tree reduction (4 stages)
    //   12     shift-and-add          (tree_result_valid -> DSA)
    //   13     drive the next plane   (lanes show the next plane; bit_sel
    //                                  already changed in cycle 12, see T_INF_PRE)
    // Column boundary (Fig. 4), after the 8th bit-step:
    //   activation (2) -> register write-back (4) -> column advance + settle (2)
    // All counts are clk cycles of the 10-20 MHz core clock (brief §4.1).
    // INF pulse per bit-step (Rev 6): PULSE_NUM_INF pulses of TINF cycles
    // (PULSE_GAP between them) while the array is read.
    localparam int TINF            = 8;   // INF pulse width (clock cycles)
    localparam int PULSE_NUM_INF   = 1;   // INF pulses per bit-step
    localparam int T_INF_TREE      = 4;   // adder-tree pipeline depth
    localparam int T_INF_SHIFT     = 1;   // DSA shift-and-add
    localparam int T_INF_DRIVE     = 1;   // drive the next bit-plane
    localparam int T_COL_ACT       = 2;   // neuron complete + activation
    localparam int T_COL_WB        = ADCS_PER_SA;                        // 4 register writes
    localparam int T_COL_ADV       = 2;   // column mux advance + array settle
    localparam int T_COL_BND       = T_COL_ACT + T_COL_WB + T_COL_ADV;   // 8
    // Registered input lanes (input_buffer data_lanes, 1-cycle latency): the
    // controller drives bit_sel one cycle ahead of the array.
    //   - S_COMPUTE starts with T_INF_PRE preload cycle(s) that load b7 of
    //     column 0 into the lane register (no pulse, no strobe).
    //   - The next plane is selected in the LAST TWO cycles of a bit-step
    //     (12, 13), so the lanes change at cycle 13, as before.
    localparam int T_INF_PRE       = 1;   // lane-register preload

    // Total cycles for a burst train: N*T + (N-1)*G (returns 0 if N < 1)
    function automatic int pulse_train_total(input int T, input int N, input int G);
        int t_safe;
        t_safe = (T < 1) ? 1 : T;
        if (N < 1)
            return 0;
        return N * t_safe + (N - 1) * G;
    endfunction

    // True when cycle_idx falls inside an active burst (not a HIZ gap)
    function automatic logic pulse_train_active(
        input int cycle_idx,
        input int T,
        input int N,
        input int G
    );
        int t_safe, chunk, r, base;
        t_safe = (T < 1) ? 1 : T;
        if (N < 1 || cycle_idx < 0)
            return 1'b0;
        chunk = t_safe + G;
        for (r = 0; r < N; r++) begin
            base = r * chunk;
            if (cycle_idx >= base && cycle_idx < base + t_safe)
                return 1'b1;
        end
        return 1'b0;
    endfunction

    localparam int PULSE_TOTAL_READ     = pulse_train_total(TREAD, PULSE_NUM_READ, PULSE_GAP);

    // Inference schedule lengths for the default parameters (the controller
    // derives its own from its TINF / PULSE_NUM_INF / PULSE_GAP parameters)
    localparam int T_INF_READ      = pulse_train_total(TINF, PULSE_NUM_INF, PULSE_GAP); // 8: INF pulse window
    localparam int INF_TREE_START_CYC = T_INF_READ;                      // 8
    localparam int T_INF_STEP      = T_INF_READ + T_INF_TREE +
                                     T_INF_SHIFT + T_INF_DRIVE;          // 14
    localparam int T_INF_COLUMN    = ACT_WIDTH * T_INF_STEP + T_COL_BND; // 120
    localparam int T_INF_COMPUTE   = T_INF_PRE + NUM_COL_POS * T_INF_COLUMN; // 1921
    localparam int PULSE_TOTAL_INF = T_INF_COMPUTE;                      // S_COMPUTE length

    //--------------------------------------------------------------------------
    // ANN core word helpers (ann_address output == host word format)
    //--------------------------------------------------------------------------
    localparam int ADDR_OUT_WIDTH = WORD_WIDTH;  // 32

    // Pack data byte with binary PE/SA/row/col indices into the 32-bit word
    function automatic logic [WORD_WIDTH-1:0] pack_ann_address(
        input logic [ACT_WIDTH-1:0]    data_byte,
        input logic [PE_ID_WIDTH-1:0]  pe_id,
        input logic [SA_ID_WIDTH-1:0]  sa_id,
        input logic [ROW_ID_WIDTH-1:0] row_id,
        input logic [COL_ID_WIDTH-1:0] col_id
    );
        return pack_ann_word(data_byte, pack_ann_addr(pe_id, sa_id, row_id, col_id));
    endfunction

    // Decode the 32-bit ANN core word into binary PE/SA/row/col indices
    function automatic void ann_address_decode(
        input  logic [WORD_WIDTH-1:0]   word,
        output logic [PE_ID_WIDTH-1:0]  o_pe_id,
        output logic [SA_ID_WIDTH-1:0]  o_sa_id,
        output logic [ROW_ID_WIDTH-1:0] o_row_id,
        output logic [COL_ID_WIDTH-1:0] o_col_id
    );
        o_pe_id  = get_pe_id(word_addr(word));
        o_sa_id  = get_sa_id(word_addr(word));
        o_row_id = get_row_id(word_addr(word));
        o_col_id = get_col_id(word_addr(word));
    endfunction

    //--------------------------------------------------------------------------
    // PROG / ERASE sequence sub-states (Rev 6: one sub-FSM shared by both;
    // only the pulse code and the pulse width differ)
    //--------------------------------------------------------------------------
    typedef enum logic [2:0] {
        PE_HIZ,
        PE_SELECT,       // wait op_done (core/setup) before PE_PULSE
        PE_PULSE,        // pulse_num pulses of TPROG / TERASE cycles
        PE_WAIT_ACK,     // after the last pulse, wait op_done before PE_COMPLETE
        PE_COMPLETE
    } pe_state_t;

    //--------------------------------------------------------------------------
    // Address Parsing Function for Direct Address Interface
    //--------------------------------------------------------------------------
    // Split the packed parallel-interface address into binary fields.
    // Layout (ann_arch_pkg): {PE[15:14], SA[13:10], ROW[9:6], COL[5:0]}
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
