//------------------------------------------------------------------------------
// ANN Controller  (Rev 7)
//------------------------------------------------------------------------------
// PROG  : S_IDLE --PROG-->  S_PROGRAM (HIZ -> SELECT -> pulse_num PROG pulses
//                                      -> WAIT_ACK -> COMPLETE) -> S_IDLE
// ERASE : S_IDLE --ERASE--> S_ERASE   (same sequence, ERASE pulses)  -> S_IDLE
//         The pulse count comes from the external pulse_num input, latched
//         when the command is accepted; pulse_num = 0 -> command ignored.
//         No verify step, no LUT, no retries (Rev 6).
// READ  : S_IDLE --READ-->  S_READ (TREAD x PULSE_NUM_READ read train)
//         -> S_IDLE.  The read weight is compared with the expected weight in
//         the READ payload (low WEIGHT_WIDTH bits) -> read_match.  This is the
//         verification step: the host programs, then READ-compares.
// INF   : S_IDLE --INF--> S_COLLECT_DATA (256 pixels -> input buffer,
//                                          pixel k -> entry / row k, in order)
//         -> S_COMPUTE (1 lane preload + column x bit-plane sweep,
//                       T_INF_COMPUTE = 1921 cycles)
//         -> S_RESULT -> S_IDLE
//         INF has no address (Rev 7): every word drives its row in all PEs
//         and all columns; ann_address[23:8] = 0 in the INF states.
// S_COMPUTE follows NEMO CS-IMC Architecture Brief Rev. 1.0 §6.2-6.3 with the
// bit order MSB first (2026-11-18): for each column position k = 0..15 the
// column mux (col_sel = k) is held while planes b7..b0 are applied.  Each
// bit-step starts with PULSE_NUM_INF (=1) INF pulse(s) of TINF (=8) cycles
// (Rev 6), then the adder tree samples; see controller_pkg.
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
    parameter int TREAD          = controller_pkg::TREAD,
    parameter int TPROG          = controller_pkg::TPROG,     // PROG pulse width (placeholder)
    parameter int TERASE         = controller_pkg::TERASE,    // ERASE pulse width (placeholder)
    parameter int TINF           = controller_pkg::TINF,      // INF pulse width per bit-step (8)
    parameter int PULSE_GAP      = controller_pkg::PULSE_GAP,
    parameter int PULSE_NUM_READ = controller_pkg::PULSE_NUM_READ,
    parameter int PULSE_NUM_INF  = controller_pkg::PULSE_NUM_INF   // INF pulses per bit-step (1)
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
    input  logic [CMD_WIDTH-1:0]          cmd,       // Command from parallel interface

    //======================================================================
    // External PROG/ERASE pulse count (pad / FPGA), latched on command accept
    //======================================================================
    input  logic [PULSE_NUM_WIDTH-1:0]    pulse_num,

    //======================================================================
    // Controller <-> ANN Core
    //======================================================================
    // ann_address (ann_arch_pkg word format, same as host word):
    //   [31:24] data byte: host payload for PROG/ERASE/READ, pixel in
    //           S_COLLECT_DATA, 0 in S_COMPUTE / S_RESULT / S_IDLE
    //   [23:8]  packed binary {PE[1:0], SA[3:0], ROW[3:0], COL[5:0]} for
    //           PROG/ERASE/READ; 0 during INF (all PEs, rows from the lanes)
    //   [7:0]   reserved (0)
    // pulses: operation / pulse mode toward core (READ/PROG/ERASE/INF)
    //======================================================================
    output logic                          ann_reset,
    // Core handshake: advances PE_SELECT -> PE_PULSE and PE_WAIT_ACK -> PE_COMPLETE
    input  logic                          op_done,
    output logic [WORD_WIDTH-1:0]         ann_address,
    output logic [2:0]                    pulses,

    // Weight read from the addressed cell (sampled at the end of a READ)
    input  logic [WEIGHT_WIDTH-1:0]       weight_read_data,

    //======================================================================
    // Controller <-> Input Buffer
    //======================================================================
    output logic [BUFFER_ADDR_WIDTH-1:0]  buf_reg_add,
    output logic [2:0]                    buf_reg_ctrl,     // buffer control signals
    output logic                          buf_read_write,   // 1 = write, 0 = read
    output logic [BUF_BIT_SEL_WIDTH-1:0]  buf_bit_sel,      // bit-plane select (MSB first: 7 -> 0 per column); registered lanes show it 1 cycle later
    output logic [BUFFER_DATA_WIDTH-1:0]  buf_data_out,     // pixel for buffer write (from parallel interface)
    input  logic                          buf_ready,
    input  logic [BUFFER_DATA_WIDTH-1:0]  buf_data,         // Data from input buffer (unused by the controller)

    //======================================================================
    // Controller -> Digital datapath (adder tree / DSA / ReLU)
    //======================================================================
    output logic                          inf_start,        // 1-cycle: last pixel accepted (a new inference starts)
    output logic                          dsa_clear,        // 1-cycle: first cycle of each column position (16 per inference)
    output logic                          tree_start,       // 1-cycle per bit-step: ADC codes valid, adder tree samples
    output logic [COL_SEL_WIDTH-1:0]      col_sel,          // column-mux select, common to all muxes; held for 8 planes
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

    //======================================================================
    // Status to higher-level
    //======================================================================
    output logic                          busy
);

    //--------------------------------------------------------------------------
    // Derived timing
    //--------------------------------------------------------------------------
    localparam int CTRL_PULSE_TOTAL_READ = pulse_train_total(TREAD, PULSE_NUM_READ, PULSE_GAP);

    // INF: pulse window + tree / shift / drive per bit-step
    localparam int INF_READ_CYCLES = pulse_train_total(TINF, PULSE_NUM_INF, PULSE_GAP);
    localparam int INF_STEP_CYCLES = INF_READ_CYCLES + T_INF_TREE + T_INF_SHIFT + T_INF_DRIVE;
    localparam int INF_CYC_PARAM_WIDTH =
        $clog2((INF_STEP_CYCLES > T_COL_BND) ? INF_STEP_CYCLES : T_COL_BND);

    // PROG/ERASE: one pulse period = width + gap
    localparam int T_PE_MAX     = (TPROG > TERASE) ? TPROG : TERASE;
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
        if (TREAD < 1 || TPROG < 1 || TERASE < 1 || TINF < 1 ||
            PULSE_NUM_READ < 1 || PULSE_NUM_INF < 1 || PULSE_GAP < 0)
            $fatal(1, "ann_controller: pulse widths/counts must be positive and PULSE_GAP non-negative");
        if (INF_STEP_CYCLES - 2 < INF_READ_CYCLES)
            $fatal(1, "ann_controller: bit-step too short to select the next plane after the INF pulse");
        if (CTRL_PULSE_TOTAL_READ > 255)
            $fatal(1, "ann_controller: READ pulse train must fit the 8-bit pulse counter");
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

    // Address fields (debug / waves)
    logic [PE_ID_WIDTH-1:0]  pe_id;
    logic [SA_ID_WIDTH-1:0]  sa_id;
    logic [ROW_ID_WIDTH-1:0] row_id;
    logic [COL_ID_WIDTH-1:0] col_id;

    `comb(
        parse_ann_address(address_reg, pe_id, sa_id, row_id, col_id);
    )

    // Accept: a PROG/ERASE with pulse_num = 0 is ignored (no pulse, stays idle)
    logic pe_cmd, pe_zero, accept;
    assign pe_cmd  = (cmd == CMD_PROG) || (cmd == CMD_ERASE);
    assign pe_zero = pe_cmd && (pulse_num == '0);
    assign accept  = (state == S_IDLE) && valid && (cmd != CMD_HIZ);

    //--------------------------------------------------------------------------
    // Data collection tracking for INF
    //--------------------------------------------------------------------------
    // INF: one start beat (S_IDLE) followed by INPUT_VECTOR_LEN pixel beats;
    // pixel k is written to input-buffer entry k (= SA k/SA_ROWS, row k%SA_ROWS).
    logic [BUFFER_ADDR_WIDTH-1:0] pixel_cnt;   // next input-buffer entry (0..INPUT_VECTOR_LEN-1)
    logic                         last_pixel;  // pixel_cnt points at the last entry

    assign last_pixel = (pixel_cnt == INPUT_VECTOR_LEN - 1);

    //--------------------------------------------------------------------------
    // S_COMPUTE sequencer: column position (outer) x bit-step (inner, MSB first)
    //--------------------------------------------------------------------------
    logic [COL_SEL_WIDTH-1:0]       col_cnt;     // current column position k (0..15)
    logic [BUF_BIT_SEL_WIDTH-1:0]   step_cnt;    // bit-step within the column (0..7); plane = 7 - step_cnt
    logic [INF_CYC_PARAM_WIDTH-1:0] inf_cyc;     // cycle within the bit-step or the boundary
    logic                           inf_bnd;     // 1 = in the column boundary (after the 8th bit-step)
    logic                           inf_pre;     // 1 = lane-register preload (first S_COMPUTE cycle)

    logic [BUF_BIT_SEL_WIDTH-1:0] cur_plane;     // plane of the current bit-step
    logic [BUF_BIT_SEL_WIDTH-1:0] next_plane;    // plane selected in the last two cycles of the bit-step
    logic                         in_compute;
    logic                         step_last;     // last cycle of a bit-step
    logic                         plane_adv;     // last two cycles of a bit-step: select the next plane
    logic                         bnd_last;      // last cycle of a column boundary
    logic                         col_last;      // current column is the last one
    logic                         compute_last;  // last cycle of S_COMPUTE
    logic                         inf_read;      // INF pulse on (array being read)

    localparam logic [BUF_BIT_SEL_WIDTH-1:0] PLANE_MSB = BUF_BIT_SEL_WIDTH'(ACT_WIDTH - 1);

    assign in_compute   = (state == S_COMPUTE);
    assign cur_plane    = PLANE_MSB - step_cnt;                          // 7, 6, ..., 0
    assign next_plane   = (step_cnt == PLANE_MSB) ? PLANE_MSB            // after b0: b7 of the next column
                                                  : cur_plane - 1'b1;
    assign step_last    = !inf_pre && !inf_bnd && (inf_cyc == INF_CYC_PARAM_WIDTH'(INF_STEP_CYCLES - 1));
    assign plane_adv    = !inf_pre && !inf_bnd && (inf_cyc >= INF_CYC_PARAM_WIDTH'(INF_STEP_CYCLES - 2));
    assign bnd_last     = !inf_pre &&  inf_bnd && (inf_cyc == INF_CYC_PARAM_WIDTH'(T_COL_BND - 1));
    assign col_last     = (col_cnt == COL_SEL_WIDTH'(NUM_COL_POS - 1));
    assign compute_last = in_compute && bnd_last && col_last;
    assign inf_read     = in_compute && !inf_pre && !inf_bnd &&
                          pulse_train_active(int'(inf_cyc), TINF, PULSE_NUM_INF, PULSE_GAP);

    //--------------------------------------------------------------------------
    // READ pulse train
    //--------------------------------------------------------------------------
    logic [7:0] pulse_cnt;     // cycle within the READ train
    logic       read_last;     // last cycle of the READ train
    logic       rd_on;

    assign read_last = (state == S_READ) && (pulse_cnt == 8'(CTRL_PULSE_TOTAL_READ - 1));
    assign rd_on     = (state == S_READ) &&
                       pulse_train_active(int'(pulse_cnt), TREAD, PULSE_NUM_READ, PULSE_GAP);

    //--------------------------------------------------------------------------
    // PROG / ERASE pulse train: pe_num_reg pulses of T_pe cycles, PULSE_GAP
    // HIZ cycles between pulses (none after the last)
    //--------------------------------------------------------------------------
    logic                       in_pe;        // S_PROGRAM or S_ERASE
    logic [PE_CYC_WIDTH-1:0]    pe_width;     // TPROG or TERASE
    logic [PE_CYC_WIDTH-1:0]    pe_cyc;       // cycle within the current pulse period
    logic [PULSE_NUM_WIDTH-1:0] pe_left;      // pulses left, including the current one
    logic                       pe_on;        // pulse high
    logic                       pe_period_end;
    logic                       pe_train_done;// last cycle of the last pulse

    assign in_pe         = (state == S_PROGRAM) || (state == S_ERASE);
    assign pe_width      = (state == S_PROGRAM) ? PE_CYC_WIDTH'(TPROG) : PE_CYC_WIDTH'(TERASE);
    assign pe_on         = in_pe && (pe_state == PE_PULSE) && (pe_cyc < pe_width);
    assign pe_period_end = (pe_cyc == pe_width + PE_CYC_WIDTH'(PULSE_GAP) - 1'b1);
    assign pe_train_done = in_pe && (pe_state == PE_PULSE) &&
                           (pe_left == PULSE_NUM_WIDTH'(1)) && (pe_cyc == pe_width - 1'b1);

    //--------------------------------------------------------------------------
    // Packed ANN core bus: host data byte + packed binary address
    //--------------------------------------------------------------------------
    // INF carries no address: every word drives its row in all PEs / SAs and
    // all columns (col_sel sweep), and the row is set by its position in the
    // input buffer (pixel_cnt).  The PE/SA/ROW/COL fields are therefore 0 in
    // S_COLLECT_DATA / S_COMPUTE / S_RESULT; pulses = INF alone tells the core
    // to run all PEs on ann_input_bits.
    always_comb begin
        unique case (state)
            S_PROGRAM, S_ERASE, S_READ: ann_address = pack_ann_word(data_reg, address_reg);
            S_COLLECT_DATA:             ann_address = pack_ann_word(data, '0);   // current pixel, no address
            default:                    ann_address = '0;                        // IDLE, COMPUTE, RESULT
        endcase
    end

    //--------------------------------------------------------------------------
    // 3-bit pulse output to the ANN core (active code only while a pulse is on)
    //--------------------------------------------------------------------------
    always_comb begin
        pulses = PULSE_MODE_HIZ;
        if (rd_on)
            pulses = PULSE_MODE_READ;
        else if (pe_on)
            pulses = (state == S_PROGRAM) ? PULSE_MODE_PROG : PULSE_MODE_ERASE;
        else if (inf_read)
            pulses = PULSE_MODE_INF;
    end

    // Pixel for the input buffer (INF collection)
    assign buf_data_out = data;

    //--------------------------------------------------------------------------
    // Digital datapath strobes (adder tree / DSA / ReLU)
    //--------------------------------------------------------------------------
    // inf_start   : the cycle the last pixel is accepted (a new inference starts;
    //               the top level invalidates the previous result).
    // dsa_clear   : first cycle of every column position (16 per inference).
    // tree_start  : first cycle after the INF pulse window of every bit-step,
    //               when the ADC codes of the current plane are valid.
    // col_sel     : column position k for the whole column; during the last
    //               T_COL_ADV boundary cycles it already shows k+1 so the mux
    //               switches and the array settles before the next column.
    // compute_done: last cycle of S_COMPUTE.
    assign inf_start    = (state == S_COLLECT_DATA) && valid && last_pixel;
    assign dsa_clear    = in_compute && !inf_pre && !inf_bnd && (step_cnt == '0) && (inf_cyc == '0);
    assign tree_start   = in_compute && !inf_pre && !inf_bnd && (inf_cyc == INF_CYC_PARAM_WIDTH'(INF_READ_CYCLES));
    assign col_sel      = !in_compute ? '0 :
                          (inf_bnd && !col_last &&
                           inf_cyc >= INF_CYC_PARAM_WIDTH'(T_COL_ACT + T_COL_WB)) ? col_cnt + 1'b1 : col_cnt;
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

    assign wait_op_done_st = in_pe && (pe_state == PE_SELECT || pe_state == PE_WAIT_ACK);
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
    // READ result: weight sampled in the last cycle of the READ pulse train and
    // compared with the expected weight carried in the READ payload
    //--------------------------------------------------------------------------
    assign read_done = read_last;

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
            pixel_cnt   <= '0;
            col_cnt     <= '0;
            step_cnt    <= '0;
            inf_cyc     <= '0;
            inf_bnd     <= 1'b0;
            inf_pre     <= 1'b0;
            pulse_cnt   <= '0;
            pe_cyc      <= '0;
            pe_left     <= '0;
        end else begin
            state    <= next_state;
            pe_state <= next_pe_state;

            // Capture address / payload / pulse count with the command
            if (accept) begin
                address_reg <= address;
                data_reg    <= data;
                pe_num_reg  <= pulse_num;
            end

            // INF pixel counter
            if (state == S_COLLECT_DATA) begin
                if (valid)
                    pixel_cnt <= last_pixel ? '0 : pixel_cnt + 1'b1;
            end else if (state == S_IDLE && next_state == S_COLLECT_DATA) begin
                pixel_cnt <= '0;
            end

            // S_COMPUTE sequencer: preload -> bit-step cycles -> 8 bit-steps -> boundary -> next column
            if (state != S_COMPUTE && next_state == S_COMPUTE) begin
                col_cnt  <= '0;
                step_cnt <= '0;
                inf_cyc  <= '0;
                inf_bnd  <= 1'b0;
                inf_pre  <= 1'b1;                          // first cycle: lane preload
            end else if (state == S_COMPUTE) begin
                if (inf_pre) begin                         // b7 of column 0 now in the lanes
                    inf_pre <= 1'b0;
                end else if (step_last) begin              // end of a bit-step
                    inf_cyc <= '0;
                    if (step_cnt == PLANE_MSB)
                        inf_bnd  <= 1'b1;                  // 8th bit-step done -> boundary
                    else
                        step_cnt <= step_cnt + 1'b1;
                end else if (bnd_last) begin               // end of the column boundary
                    inf_cyc  <= '0;
                    inf_bnd  <= 1'b0;
                    step_cnt <= '0;
                    col_cnt  <= col_last ? '0 : col_cnt + 1'b1;
                end else begin
                    inf_cyc <= inf_cyc + 1'b1;
                end
            end

            // READ train counter
            if (state == S_READ && !read_last)
                pulse_cnt <= pulse_cnt + 1'b1;
            else
                pulse_cnt <= '0;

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
            // READ: one READ train, then compare (read_done) and return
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
            // 1 preload cycle, then 16 column positions x (8 bit-steps of
            // INF_STEP_CYCLES + boundary of T_COL_BND).  Bit-planes MSB first.
            // buf_bit_sel leads the (registered) lanes by one cycle: b7 in the
            // preload, the next plane in the last two cycles of each bit-step
            // (lanes change in the last one), and the MSB of the next column
            // through the boundary.
            S_COMPUTE: begin
                busy            = 1'b1;
                buf_reg_ctrl    = CTRL_COMPUTE;
                buf_bit_sel     = (inf_pre || inf_bnd) ? PLANE_MSB  :
                                  plane_adv            ? next_plane : cur_plane;
                if (compute_last)
                    next_state = S_RESULT;
            end

            //--------------------------------------------------------------
            // RESULT: one cycle, back to idle
            //--------------------------------------------------------------
            S_RESULT: begin
                busy         = 1'b1;
                buf_reg_ctrl = CTRL_RESULT_OUT;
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

    // buf_ready / buf_data / pe_id..col_id are not needed by the FSM
    logic _unused_ok;
    assign _unused_ok = buf_ready ^ ^buf_data ^ ^pe_id ^ ^sa_id ^ ^row_id ^ ^col_id;

endmodule
