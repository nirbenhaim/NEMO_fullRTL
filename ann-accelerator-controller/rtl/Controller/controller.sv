//------------------------------------------------------------------------------
// ANN Controller  (Rev 8)
//------------------------------------------------------------------------------
// PROG  : S_IDLE --PROG-->  S_PROGRAM (HIZ -> SELECT -> pulse_num PROG pulses
//                                      -> WAIT_ACK -> COMPLETE) -> S_IDLE
// ERASE : S_IDLE --ERASE--> S_ERASE   (same sequence, ERASE pulses)  -> S_IDLE
//         The pulse count and the pulse width come from the external inputs
//         pulse_num and pulse_width (clk cycles, shared by PROG and ERASE),
//         latched when the command is accepted; either = 0 -> command
//         ignored.
// READ  : S_IDLE --READ-->  S_READ (1 setup cycle, then mode READ until
//         op_done) -> S_IDLE.  The weight is sampled with op_done and compared
//         with the expected weight in the READ payload -> read_match.
// INF   : S_IDLE --INF--> S_COLLECT_DATA (256 words -> input buffer,
//                                          word k -> entry / row k, in order)
//         -> S_COMPUTE (1 lane preload + column x bit-plane sweep,
//                       T_INF_COMPUTE = 133 cycles: 16 back-to-back
//                       8-cycle columns + 4-cycle tail)
//         -> S_RESULT -> S_IDLE
//
// Rev 8 (Documentation of changes for NEMO at the ANN controller level and
// the wrapper):
//   - The analog core is driven by two 256-bit selector buses and the mode:
//       sel_WL[255:0]  row selectors,    bit = SA*16 + ROW
//       sel_BL[255:0]  column selectors, bit = PE*64 + COL
//       pulses[2:0]    mode = s2 s1 s0, common to every cell
//     PROG / ERASE / READ: one-hot sel_WL / sel_BL at the cell address, held
//     for the whole operation.  INF: sel_WL = the current bit-plane of the
//     256 input words (row k <- word k, b7 first), sel_BL = columns k, 16+k,
//     32+k, 48+k of every PE (k = column position).
//     ann_address (packed address word) is removed.
//   - READ holds mode READ until op_done (TREAD / PULSE_NUM_READ removed).
//   - INF holds mode INF for the whole sweep; bit-steps are pipelined: each
//     plane is held TINF = 1 cycle (one ADC conversion, corrected
//     2026-12-14, was 8) and the adder tree of a plane (one more cycle)
//     overlaps the next plane's conversion (PULSE_NUM_INF removed).  See
//     controller_pkg for the schedule.
//
//   - sel_COL_MUX[15:0] (2026-12-14): select of the 16:1 column muxes in
//     front of the ADCs (one mux per ADC, 16 muxes = 4 per PE), one-hot,
//     common to all 16 muxes.  Bit k = mux input k = columns k, 16+k, 32+k,
//     48+k of every PE (the mux of ADC g passes column g*16 + k), i.e. the
//     same column position as sel_BL: 0,16,32,48 -> 1,17,33,49 -> ...
//     -> 15,31,47,63.  0 outside INF.
//
//   - analog_data_clk: clock for the analog section.  It runs only while
//     the mode is not HIZ (the mode and selectors are valid) and is the
//     inverted core clock, so its rising edge is in the middle of each
//     data cycle: one rising edge per mode cycle (PROG / ERASE: pulse_width
//     per pulse, READ: until op_done, INF: 1 per bit-plane).  Made
//     by the glitch-free gate analog_clk_gate.
//
// Glitch rules for the selectors: they change only while the mode is HIZ
// (PROG / ERASE / READ set-up and release), or come straight from flops (INF
// rows = registered input lanes; INF columns and sel_COL_MUX = registered
// one-hot).
//
// Clean-up (Roman's interface review, 2026-12): the unused input-buffer ports
// buf_ready / buf_data and the debug address split (parse_ann_address ->
// pe_id..col_id) are removed; S_RESULT leaves the buffer in CTRL_IDLE.
//------------------------------------------------------------------------------


`include "../common/macros.svh"

import ann_arch_pkg::*;
import controller_pkg::*;
import input_buffer_pkg::*;
import parallel_interface_pkg::*;

module ann_controller #(
    // Packed {PE,SA,ROW,COL} address width; must equal ann_arch_pkg::WEIGHT_ADDR_WIDTH (16)
    parameter int ADDR_WIDTH   = controller_pkg::DEFAULT_ADDR_WIDTH,
    // Weight precision; must be 1..BUFFER_DATA_WIDTH (4 for Y-Flash)
    parameter int WEIGHT_WIDTH = controller_pkg::DEFAULT_WEIGHT_WIDTH,
    // Watchdogs (clk cycles): abort to S_IDLE and raise op_timeout when exceeded
    parameter int OP_DONE_TIMEOUT = controller_pkg::DEFAULT_OP_DONE_TIMEOUT,  // wait for op_done
    parameter int COLLECT_TIMEOUT = controller_pkg::DEFAULT_COLLECT_TIMEOUT,  // gap between pixel beats
    // Pulse generation configuration (widths in clk cycles)
    parameter int TINF           = controller_pkg::TINF,      // INF plane hold = one ADC conversion (1)
    parameter int PULSE_GAP      = controller_pkg::PULSE_GAP  // HIZ cycles between PROG / ERASE pulses
) (
    //======================================================================
    // Global
    //======================================================================
    input  logic                          clk,
    input  logic                          rst_n,

    //======================================================================
    // Controller <-> Parallel Interface
    //======================================================================
    input  logic                          valid,     // One-cycle strobe: new command/data beat
    input  logic [ACT_WIDTH-1:0]          data,      // data byte from parallel interface
    input  logic [ADDR_WIDTH-1:0]         address,   // packed {PE,SA,ROW,COL} from parallel interface
    input  logic [CMD_WIDTH-1:0]          cmd,       // host_cmd (mode) from parallel interface

    //======================================================================
    // PROG/ERASE pulse count and width (fields of the host frame), latched on
    // command accept
    //======================================================================
    input  logic [PULSE_NUM_WIDTH-1:0]    pulse_num,
    input  logic [PULSE_WIDTH_WIDTH-1:0]  pulse_width, // clk cycles per pulse, PROG and ERASE

    //======================================================================
    // Controller <-> ANN Core
    //======================================================================
    output logic                          ann_reset,
    // Core handshake: PE_SELECT -> PE_PULSE, PE_WAIT_ACK -> PE_COMPLETE,
    // and the end of a READ
    input  logic                          op_done,
    output logic [NUM_WL-1:0]             sel_WL,    // row selectors,    bit = SA*16 + ROW
    output logic [NUM_BL-1:0]             sel_BL,    // column selectors, bit = PE*64 + COL
    output logic [NUM_COL_POS-1:0]        sel_COL_MUX, // column-mux select (16:1 muxes in front of the ADCs), one-hot: bit k = cols k,16+k,32+k,48+k (INF only)
    output logic [2:0]                    pulses,    // cell mode s2 s1 s0 (pulses[0] = s0)
    output logic                          analog_data_clk, // analog clock: ~clk while pulses != HIZ, else 0

    // Weight read from the addressed cell (sampled with op_done in a READ)
    input  logic [WEIGHT_WIDTH-1:0]       weight_read_data,

    //======================================================================
    // Controller <-> Input Buffer
    //======================================================================
    output logic [BUFFER_ADDR_WIDTH-1:0]  buf_reg_add,
    output logic [2:0]                    buf_reg_ctrl,     // buffer control signals
    output logic                          buf_read_write,   // 1 = write, 0 = read
    output logic [BUF_BIT_SEL_WIDTH-1:0]  buf_bit_sel,      // bit-plane select (MSB first: 7 -> 0 per column); registered lanes show it 1 cycle later
    output logic [BUFFER_DATA_WIDTH-1:0]  buf_data_out,     // pixel for buffer write (from parallel interface)
    input  logic [NUM_DATA_LINES-1:0]     buf_lanes,        // registered bit-plane lanes (0 outside CTRL_COMPUTE) -> sel_WL

    //======================================================================
    // Controller -> Digital datapath (adder tree / DSA / ReLU)
    //======================================================================
    output logic                          inf_start,        // 1-cycle: last pixel accepted (a new inference starts)
    output logic                          dsa_clear,        // 1-cycle: first cycle of each column position (16 per inference)
    output logic                          tree_start,       // 1-cycle per bit-step: ADC codes valid, adder tree samples
    output logic [COL_SEL_WIDTH-1:0]      col_sel,          // column position k (registered, = the one-hot on sel_BL)
    output logic                          compute_done,     // 1-cycle: last cycle of the last column (COMPUTE -> RESULT)

    //======================================================================
    // Error status to higher-level
    //======================================================================
    output logic                          op_timeout,       // sticky: last command aborted by a watchdog; cleared by next command

    //======================================================================
    // READ result to higher-level
    //======================================================================
    output logic [WEIGHT_WIDTH-1:0]       read_data,        // weight sampled at the end of the last READ
    output logic                          read_match,       // read_data == expected weight (READ payload)
    output logic                          read_done,        // 1-cycle: read_data / read_match updated (end of S_READ)
    output logic [ADDR_WIDTH-1:0]         read_addr,        // address of the current / last command (valid with read_done)

    //======================================================================
    // Status to higher-level
    //======================================================================
    output logic                          busy
);

    //--------------------------------------------------------------------------
    // Derived timing
    //--------------------------------------------------------------------------
    // INF: a bit-step is the TINF-cycle plane window; columns follow each
    // other with no gap; after the last column a T_INF_TAIL-cycle tail lets
    // the tree / DSA / activation / output write of column 15 finish.
    localparam int INF_STEP_CYCLES = TINF;
    localparam int INF_CYC_MAX     = (INF_STEP_CYCLES > T_INF_TAIL) ? INF_STEP_CYCLES : T_INF_TAIL;
    localparam int INF_CYC_PARAM_WIDTH = $clog2(INF_CYC_MAX + 1);

    // PROG/ERASE: one pulse period = width + gap
    localparam int T_PE_MAX     = (1 << PULSE_WIDTH_WIDTH) - 1;   // widest pulse_width
    localparam int PE_CYC_WIDTH = $clog2(T_PE_MAX + PULSE_GAP + 1);

    //--------------------------------------------------------------------------
    // Elaboration-time consistency checks
    //--------------------------------------------------------------------------
    initial begin
        if (ADDR_WIDTH != WEIGHT_ADDR_WIDTH)
            $fatal(1, "ann_controller: ADDR_WIDTH (%0d) must equal ann_arch_pkg::WEIGHT_ADDR_WIDTH (%0d)",
                   ADDR_WIDTH, WEIGHT_ADDR_WIDTH);
        if (WEIGHT_WIDTH < 1 || WEIGHT_WIDTH > ACT_WIDTH)
            $fatal(1, "ann_controller: WEIGHT_WIDTH (%0d) must be 1..%0d", WEIGHT_WIDTH, ACT_WIDTH);
        if (TINF < 1 || PULSE_GAP < 0)
            $fatal(1, "ann_controller: pulse widths must be positive and PULSE_GAP non-negative");
        if (NUM_DATA_LINES != NUM_WL)
            $fatal(1, "ann_controller: input lanes (%0d) must equal the WL selectors (%0d)",
                   NUM_DATA_LINES, NUM_WL);
        if (T_INF_TAIL < T_INF_TREE + T_INF_SHIFT + 1)
            $fatal(1, "ann_controller: the tail must cover the last tree result, DSA step and act_sat");
    end

    //--------------------------------------------------------------------------
    // FSM state
    //--------------------------------------------------------------------------
    controller_state_t state, next_state;
    pe_state_t         pe_state, next_pe_state;   // PROG / ERASE sub-FSM

    //--------------------------------------------------------------------------
    // Command capture (S_IDLE accept)
    //--------------------------------------------------------------------------
    logic [ADDR_WIDTH-1:0]      address_reg;   // packed address of the command (PROG/ERASE/READ; unused by INF)
    logic [ACT_WIDTH-1:0]       data_reg;      // payload of the command
    logic [PULSE_NUM_WIDTH-1:0] pe_num_reg;    // latched external pulse count
    logic [PULSE_WIDTH_WIDTH-1:0] pe_width_reg; // latched external pulse width

    // Accept: a PROG/ERASE with pulse_num = 0 or pulse_width = 0 is ignored
    // (no pulse, stays idle)
    logic pe_cmd, pe_zero, accept;
    assign pe_cmd  = (cmd == CMD_PROG) || (cmd == CMD_ERASE);
    assign pe_zero = pe_cmd && ((pulse_num == '0) || (pulse_width == '0));
    assign accept  = (state == S_IDLE) && valid && (cmd != CMD_HIZ);

    //--------------------------------------------------------------------------
    // Data collection tracking for INF
    //--------------------------------------------------------------------------
    // INF: one start beat (S_IDLE) followed by INPUT_VECTOR_LEN pixel beats;
    // pixel k is written to input-buffer entry k (= row k = sel_WL bit k).
    logic [BUFFER_ADDR_WIDTH-1:0] pixel_cnt;   // next input-buffer entry (0..INPUT_VECTOR_LEN-1)
    logic                         last_pixel;  // pixel_cnt points at the last entry

    assign last_pixel = (pixel_cnt == INPUT_VECTOR_LEN - 1);

    //--------------------------------------------------------------------------
    // S_COMPUTE sequencer: column position (outer) x bit-step (inner, MSB first)
    //--------------------------------------------------------------------------
    logic [COL_SEL_WIDTH-1:0]       col_cnt;     // current column position k (0..15)
    logic [BUF_BIT_SEL_WIDTH-1:0]   step_cnt;    // bit-step within the column (0..7); plane = 7 - step_cnt
    logic [INF_CYC_PARAM_WIDTH-1:0] inf_cyc;     // cycle within the bit-step or the tail
    logic                           inf_tail;    // 1 = in the tail after the last column
    logic                           inf_pre;     // 1 = lane-register preload (first S_COMPUTE cycle)

    logic [BUF_BIT_SEL_WIDTH-1:0] cur_plane;     // plane of the current bit-step
    logic [BUF_BIT_SEL_WIDTH-1:0] next_plane;    // plane selected in the last cycle of the bit-step
    logic                         in_compute;
    logic                         step_last;     // last cycle of a bit-step (selects the next plane)
    logic                         tail_last;     // last cycle of the tail
    logic                         col_last;      // current column is the last one
    logic                         compute_last;  // last cycle of S_COMPUTE
    logic                         inf_on;        // S_COMPUTE after the preload (sweep + tail)
    logic                         inf_mode;      // mode INF: the sweep + the first tail cycle

    localparam logic [BUF_BIT_SEL_WIDTH-1:0] PLANE_MSB = BUF_BIT_SEL_WIDTH'(ACT_WIDTH - 1);

    assign in_compute   = (state == S_COMPUTE);
    assign cur_plane    = PLANE_MSB - step_cnt;                          // 7, 6, ..., 0
    assign next_plane   = (step_cnt == PLANE_MSB) ? PLANE_MSB            // after b0: b7 of the next column
                                                  : cur_plane - 1'b1;
    assign step_last    = !inf_pre && !inf_tail && (inf_cyc == INF_CYC_PARAM_WIDTH'(INF_STEP_CYCLES - 1));
    assign tail_last    = !inf_pre &&  inf_tail && (inf_cyc == INF_CYC_PARAM_WIDTH'(T_INF_TAIL - 1));
    assign col_last     = (col_cnt == COL_SEL_WIDTH'(NUM_COL_POS - 1));
    assign compute_last = in_compute && tail_last;
    assign inf_on       = in_compute && !inf_pre;
    assign inf_mode     = inf_on && !(inf_tail && (inf_cyc != '0));

    //--------------------------------------------------------------------------
    // READ: one set-up cycle (selectors settle, mode HIZ), then mode READ
    // until op_done
    //--------------------------------------------------------------------------
    logic rd_go;       // past the set-up cycle of S_READ
    logic rd_on;       // mode READ
    logic read_last;   // op_done while READ is on: last cycle of the READ

    assign rd_on     = (state == S_READ) && rd_go;
    assign read_last = rd_on && op_done;

    //--------------------------------------------------------------------------
    // PROG / ERASE pulse train: pe_num_reg pulses of pe_width_reg cycles, PULSE_GAP
    // HIZ cycles between pulses (none after the last)
    //--------------------------------------------------------------------------
    logic                       in_pe;        // S_PROGRAM or S_ERASE
    logic [PE_CYC_WIDTH-1:0]    pe_width;     // latched pulse_width
    logic [PE_CYC_WIDTH-1:0]    pe_cyc;       // cycle within the current pulse period
    logic [PULSE_NUM_WIDTH-1:0] pe_left;      // pulses left, including the current one
    logic                       pe_on;        // pulse high
    logic                       pe_period_end;
    logic                       pe_train_done;// last cycle of the last pulse

    assign in_pe         = (state == S_PROGRAM) || (state == S_ERASE);
    assign pe_width      = PE_CYC_WIDTH'(pe_width_reg);
    assign pe_on         = in_pe && (pe_state == PE_PULSE) && (pe_cyc < pe_width);
    assign pe_period_end = (pe_cyc == pe_width + PE_CYC_WIDTH'(PULSE_GAP) - 1'b1);
    assign pe_train_done = in_pe && (pe_state == PE_PULSE) &&
                           (pe_left == PULSE_NUM_WIDTH'(1)) && (pe_cyc == pe_width - 1'b1);

    //--------------------------------------------------------------------------
    // Cell mode s2 s1 s0 ('pulses'): command + pulse timing
    //--------------------------------------------------------------------------
    always_comb begin
        pulses = PULSE_MODE_HIZ;
        if (rd_on)
            pulses = PULSE_MODE_READ;
        else if (pe_on)
            pulses = (state == S_PROGRAM) ? PULSE_MODE_PROG : PULSE_MODE_ERASE;
        else if (inf_mode)
            pulses = PULSE_MODE_INF;
    end

    //--------------------------------------------------------------------------
    // Analog clock: runs while the mode (and the selectors) are valid
    //--------------------------------------------------------------------------
    // Enable = mode is not HIZ.  The gate latches it while clk is high, so
    // the decode of 'pulses' may settle freely; the output is ~clk, i.e. its
    // rising edges fall in the middle of the data cycles.
    analog_clk_gate u_analog_clk_gate (
        .clk   (clk),
        .rst_n (rst_n),
        .en    (pulses != PULSE_MODE_HIZ),
        .gclk  (analog_data_clk)
    );

    //--------------------------------------------------------------------------
    // WL / BL selectors
    //--------------------------------------------------------------------------
    // Addressed operations (PROG / ERASE / READ): one-hot at the cell.
    // sel_addr_en is a flop: it rises with the first cycle of the operation
    // (mode still HIZ: PE_HIZ / READ set-up) and falls one cycle after the
    // operation ends, i.e. after the mode is back to HIZ.  address_reg only
    // changes when a command is accepted in S_IDLE, while the mode is HIZ.
    //
    // INF: rows = registered input lanes (0 outside CTRL_COMPUTE); columns =
    // the registered one-hot col_oh, replicated to every 16-column group of
    // every PE (sel_BL bit PE*64 + g*16 + k).  col_oh is set to column 0 in
    // the preload cycle, moves to k+1 at the end of the column's 8th bit-step
    // (each column is held for exactly 8 bit-steps), and is cleared after
    // the first tail cycle.
    //
    // The two sources are never active together, so they are OR-ed.
    logic                     sel_addr_en;
    logic [NUM_COL_POS-1:0]   col_oh;          // one-hot column position
    logic [COL_SEL_WIDTH-1:0] col_sel_q;       // binary column position (= col_oh)
    logic                     col_adv;         // load column k+1 (last cycle of the 8th bit-step)

    function automatic logic addr_state(input controller_state_t s);
        return (s == S_PROGRAM) || (s == S_ERASE) || (s == S_READ);
    endfunction

    assign col_adv = in_compute && step_last && (step_cnt == PLANE_MSB) && !col_last;

    always_comb begin
        sel_WL = buf_lanes;
        sel_BL = {(NUM_BL / NUM_COL_POS){col_oh}};
        if (sel_addr_en) begin
            sel_WL[wl_index(address_reg)] = 1'b1;
            sel_BL[bl_index(address_reg)] = 1'b1;
        end
    end

    assign col_sel = col_sel_q;

    // column-mux select (16:1 muxes in front of the ADCs): the same registered
    // one-hot as the INF column selectors (bit k -> input k of every column
    // mux = column g*16 + k for ADC g), so the column muxes and the BL muxes
    // switch on the same clock edge.
    assign sel_COL_MUX = col_oh;

    // Pixel for the input buffer (INF collection)
    assign buf_data_out = data;

    //--------------------------------------------------------------------------
    // Digital datapath strobes (adder tree / DSA / ReLU)
    //--------------------------------------------------------------------------
    // inf_start   : the cycle the last pixel is accepted (a new inference starts;
    //               the top level invalidates the previous result).
    // tree_start  : first cycle after each plane window: cycle 0 of every
    //               bit-step but the very first, and of the tail (b0 of the
    //               last column); 8 per column, 128 per inference.
    // dsa_clear   : with the FIRST tree_start of every column (cycle 0 of
    //               bit-step 1): the DSA loads that tree result instead of
    //               shifting the previous column's acc (16 per inference).
    // compute_done: last cycle of S_COMPUTE.
    assign inf_start    = (state == S_COLLECT_DATA) && valid && last_pixel;
    assign dsa_clear    = inf_on && !inf_tail && (step_cnt == BUF_BIT_SEL_WIDTH'(1)) && (inf_cyc == '0);
    assign tree_start   = inf_on && (inf_cyc == '0) &&
                          (inf_tail || (step_cnt != '0) || (col_cnt != '0));
    assign compute_done = compute_last;

    //--------------------------------------------------------------------------
    // Watchdogs: op_done handshakes and pixel-beat gaps
    //--------------------------------------------------------------------------
    localparam int TIMEOUT_MAX = (OP_DONE_TIMEOUT > COLLECT_TIMEOUT) ? OP_DONE_TIMEOUT : COLLECT_TIMEOUT;
    localparam int TIMEOUT_W   = $clog2(TIMEOUT_MAX + 1);

    logic                 wait_op_done_st;   // in a state that waits for op_done
    logic                 wait_pixel_st;     // collecting pixels, waiting for a beat
    logic [TIMEOUT_W-1:0] wd_cnt;            // cycles spent waiting
    logic                 timeout_hit;       // abort this cycle

    assign wait_op_done_st = (in_pe && (pe_state == PE_SELECT || pe_state == PE_WAIT_ACK)) || rd_on;
    assign wait_pixel_st   = (state == S_COLLECT_DATA);

    assign timeout_hit = (wait_op_done_st && !op_done && (wd_cnt >= OP_DONE_TIMEOUT - 1)) ||
                         (wait_pixel_st   && !valid   && (wd_cnt >= COLLECT_TIMEOUT - 1));

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            wd_cnt <= '0;
        else if ((wait_op_done_st && !op_done) || (wait_pixel_st && !valid))
            wd_cnt <= timeout_hit ? '0 : wd_cnt + 1'b1;
        else
            wd_cnt <= '0;                     // progress made (or not waiting)
    end

    //--------------------------------------------------------------------------
    // Error status (sticky until the next command is accepted in S_IDLE)
    //--------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            op_timeout <= 1'b0;
        else if (timeout_hit)
            op_timeout <= 1'b1;
        else if (accept)
            op_timeout <= 1'b0;
    end

    //--------------------------------------------------------------------------
    // READ result: weight sampled with op_done and compared with the expected
    // weight carried in the READ payload
    //--------------------------------------------------------------------------
    assign read_done = read_last;
    assign read_addr = address_reg;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            read_data  <= '0;
            read_match <= 1'b0;
        end else if (read_done) begin
            read_data  <= weight_read_data;
            read_match <= (weight_read_data == data_reg[WEIGHT_WIDTH-1:0]);
        end
    end

    //--------------------------------------------------------------------------
    // Sequential state
    //--------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state       <= S_IDLE;
            pe_state    <= PE_HIZ;
            address_reg <= '0;
            data_reg    <= '0;
            pe_num_reg  <= '0;
            pe_width_reg <= '0;
            pixel_cnt   <= '0;
            col_cnt     <= '0;
            step_cnt    <= '0;
            inf_cyc     <= '0;
            inf_tail    <= 1'b0;
            inf_pre     <= 1'b0;
            rd_go       <= 1'b0;
            pe_cyc      <= '0;
            pe_left     <= '0;
            sel_addr_en <= 1'b0;
            col_oh      <= '0;
            col_sel_q   <= '0;
        end else begin
            state    <= next_state;
            pe_state <= next_pe_state;

            // Capture address / payload / pulse count / pulse width with the command
            if (accept) begin
                address_reg  <= address;
                data_reg     <= data;
                pe_num_reg   <= pulse_num;
                pe_width_reg <= pulse_width;
            end

            // Addressed selectors: from the first cycle of PROG / ERASE / READ
            // until one cycle after it ends
            sel_addr_en <= addr_state(next_state) || addr_state(state);

            // READ: mode READ from the second S_READ cycle
            rd_go <= (state == S_READ) && (next_state == S_READ);

            // INF pixel counter
            if (state == S_COLLECT_DATA) begin
                if (valid)
                    pixel_cnt <= last_pixel ? '0 : pixel_cnt + 1'b1;
            end else if (state == S_IDLE && next_state == S_COLLECT_DATA) begin
                pixel_cnt <= '0;
            end

            // Column selectors (registered one-hot + binary)
            if (state != S_COMPUTE && next_state == S_COMPUTE) begin
                col_oh    <= NUM_COL_POS'(1);              // column 0 during the preload
                col_sel_q <= '0;
            end else if ((state == S_COMPUTE && next_state != S_COMPUTE) ||
                         (inf_tail && (inf_cyc == '0))) begin
                col_oh    <= '0;                           // released with the mode
                col_sel_q <= '0;
            end else if (col_adv) begin
                col_oh    <= {col_oh[NUM_COL_POS-2:0], 1'b0};
                col_sel_q <= col_cnt + 1'b1;
            end

            // S_COMPUTE sequencer: preload -> 16 x 8 bit-steps (no gap) -> tail
            if (state != S_COMPUTE && next_state == S_COMPUTE) begin
                col_cnt  <= '0;
                step_cnt <= '0;
                inf_cyc  <= '0;
                inf_tail <= 1'b0;
                inf_pre  <= 1'b1;                          // first cycle: lane preload
            end else if (state == S_COMPUTE) begin
                if (inf_pre) begin                         // b7 of column 0 now in the lanes
                    inf_pre <= 1'b0;
                end else if (step_last) begin              // end of a bit-step
                    inf_cyc <= '0;
                    if (step_cnt == PLANE_MSB) begin       // 8th bit-step done
                        step_cnt <= '0;
                        if (col_last)
                            inf_tail <= 1'b1;              // last column -> tail
                        else
                            col_cnt  <= col_cnt + 1'b1;    // next column, no gap
                    end else begin
                        step_cnt <= step_cnt + 1'b1;
                    end
                end else if (tail_last) begin              // end of the tail
                    inf_cyc  <= '0;
                    inf_tail <= 1'b0;
                    col_cnt  <= '0;
                end else begin
                    inf_cyc <= inf_cyc + 1'b1;
                end
            end

            // PROG / ERASE train counters
            if (pe_state != PE_PULSE && next_pe_state == PE_PULSE) begin
                pe_cyc  <= '0;
                pe_left <= pe_num_reg;
            end else if (pe_state == PE_PULSE) begin
                if (pe_period_end) begin
                    pe_cyc  <= '0;
                    pe_left <= pe_left - 1'b1;
                end else begin
                    pe_cyc  <= pe_cyc + 1'b1;
                end
            end
        end
    end

    //--------------------------------------------------------------------------
    // Main FSM: outputs + next-state logic
    //--------------------------------------------------------------------------
    always_comb begin
        ann_reset       = 1'b0;
        buf_reg_add     = '0;
        buf_reg_ctrl    = CTRL_IDLE;
        buf_read_write  = 1'b0;   // 0 = read, 1 = write
        buf_bit_sel     = '0;
        busy            = 1'b0;
        next_state      = state;
        next_pe_state   = pe_state;

        unique case (state)

            //--------------------------------------------------------------
            // IDLE: wait for a command beat from the parallel interface
            //--------------------------------------------------------------
            S_IDLE: begin
                next_pe_state = PE_HIZ;
                if (valid && !pe_zero) begin
                    unique case (cmd)
                        CMD_PROG:  next_state = S_PROGRAM;
                        CMD_ERASE: next_state = S_ERASE;
                        CMD_READ:  next_state = S_READ;
                        CMD_INF:   next_state = S_COLLECT_DATA;
                        default:   next_state = S_IDLE;
                    endcase
                end
            end

            //--------------------------------------------------------------
            // PROGRAM / ERASE: identical sequence, pe_num_reg pulses
            //--------------------------------------------------------------
            S_PROGRAM,
            S_ERASE: begin
                busy = 1'b1;
                unique case (pe_state)
                    PE_HIZ:      next_pe_state = PE_SELECT;
                    PE_SELECT:   next_pe_state = op_done ? PE_PULSE : PE_SELECT;
                    PE_PULSE:    next_pe_state = pe_train_done ? PE_WAIT_ACK : PE_PULSE;
                    PE_WAIT_ACK: next_pe_state = op_done ? PE_COMPLETE : PE_WAIT_ACK;
                    PE_COMPLETE: begin
                        next_state    = S_IDLE;
                        next_pe_state = PE_HIZ;
                    end
                    default:     next_pe_state = PE_HIZ;
                endcase
            end

            //--------------------------------------------------------------
            // READ: set-up cycle, mode READ until op_done, compare, return
            //--------------------------------------------------------------
            S_READ: begin
                busy = 1'b1;
                if (read_last)
                    next_state = S_IDLE;
            end

            //--------------------------------------------------------------
            // COLLECT_DATA: write INPUT_VECTOR_LEN pixels to the input buffer
            //--------------------------------------------------------------
            S_COLLECT_DATA: begin
                busy            = 1'b1;
                buf_reg_add     = pixel_cnt;
                buf_reg_ctrl    = CTRL_DATA_LOAD;
                buf_read_write  = valid;             // write only on an accepted beat
                if (valid && last_pixel)
                    next_state = S_COMPUTE;
            end

            //--------------------------------------------------------------
            // COMPUTE: column x bit-plane sweep (INF command)
            //--------------------------------------------------------------
            // 1 preload cycle, then 16 column positions x 8 bit-steps of
            // TINF cycles, back to back, then the T_INF_TAIL-cycle tail.
            // Bit-planes MSB first.  buf_bit_sel leads the (registered) lanes
            // by one cycle: b7 in the preload, the next plane in the last
            // cycle of each bit-step (b7 of the next column after b0).  The
            // lanes are released in the tail (0 from its second cycle).
            S_COMPUTE: begin
                busy            = 1'b1;
                buf_reg_ctrl    = inf_tail ? CTRL_IDLE : CTRL_COMPUTE;
                buf_bit_sel     = inf_tail  ? '0         :
                                  inf_pre   ? PLANE_MSB  :
                                  step_last ? next_plane : cur_plane;
                if (compute_last)
                    next_state = S_RESULT;
            end

            //--------------------------------------------------------------
            // RESULT: one cycle, back to idle
            //--------------------------------------------------------------
            S_RESULT: begin
                busy         = 1'b1;              // buffer idle (lanes already off)
                next_state   = S_IDLE;
            end

            default: begin
                next_state    = S_IDLE;
                next_pe_state = PE_HIZ;
            end

        endcase

        // Watchdog abort: return to idle from any waiting state
        if (timeout_hit) begin
            next_state    = S_IDLE;
            next_pe_state = PE_HIZ;
        end
    end

endmodule
