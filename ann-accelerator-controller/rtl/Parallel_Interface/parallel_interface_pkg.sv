//------------------------------------------------------------------------------
// Parallel Interface Package
//------------------------------------------------------------------------------

package parallel_interface_pkg;

    // Geometry + word format (used internally; importers must import
    // ann_arch_pkg themselves - package imports are not re-exported)
    import ann_arch_pkg::*;

    //--------------------------------------------------------------------------
    // Command Signal Definitions (5 commands, 3 bits)
    //--------------------------------------------------------------------------
    localparam int CMD_WIDTH = 3;

    typedef enum logic [2:0] {
        CMD_HIZ   = 3'b000,  // High-Z (idle, no pulses)
        CMD_READ  = 3'b001,  // Read one cell and compare with the expected weight (verification)
        CMD_PROG  = 3'b010,  // pulse_num PROG pulses at the specified address
        CMD_ERASE = 3'b011,  // pulse_num ERASE pulses at the specified address
        CMD_INF   = 3'b100   // Inference: start beat + 256 pixel beats (address ignored)
    } cmd_t;

    //--------------------------------------------------------------------------
    // Host data word layout (ann_arch_pkg)
    //--------------------------------------------------------------------------
    //   host_data[31:24] = data byte (PROG / ERASE: pulse_num; READ: expected
    //                      weight in [27:24]; INF: pixel)
    //   host_data[23:8]  = packed binary address {PE[1:0], SA[3:0], ROW[3:0], COL[5:0]}
    //                      (PE 0-3, SA 0-15, ROW 0-15, COL 0-63, counted from 0)
    //   host_data[7:0]   = PROG / ERASE: pulse_width; other commands: reserved,
    //                      must be zero
    //
    // Command is not inside the 32-bit word; parallel_interface exposes an
    // explicit host_cmd[2:0] port (SPI frame = {host_data[31:0], host_cmd[2:0]}).
    //
    // Controller receives address[WEIGHT_ADDR_WIDTH-1:0] = host_data[23:8]
    // unchanged (same packed layout as the controller's weight address).
    // INF ignores it: pixel k goes to input-buffer row k by arrival order.
    //--------------------------------------------------------------------------

    // PROG / ERASE frames carry pulse_num in [31:24] and pulse_width in [7:0]
    function automatic logic cmd_has_pulse_fields(input logic [CMD_WIDTH-1:0] host_cmd);
        return (host_cmd == CMD_PROG) || (host_cmd == CMD_ERASE);
    endfunction

    // Host word is well-formed: every field in range, and the reserved bits zero
    // (PROG / ERASE have no reserved bits: [7:0] is pulse_width)
    function automatic logic host_word_is_valid(input logic [WORD_WIDTH-1:0] host_data,
                                                input logic [CMD_WIDTH-1:0]  host_cmd);
        return (cmd_has_pulse_fields(host_cmd) || word_rsvd_is_zero(host_data)) &&
               addr_in_range(word_addr(host_data));
    endfunction

    // Build host_data word from packed address + data byte (TB / software)
    function automatic logic [WORD_WIDTH-1:0] build_host_ann_word(
        input logic [ACT_WIDTH-1:0]         data_byte,
        input logic [WEIGHT_ADDR_WIDTH-1:0] parallel_addr
    );
        return pack_ann_word(data_byte, parallel_addr);
    endfunction

    // Build a PROG / ERASE host_data word (TB / software)
    function automatic logic [WORD_WIDTH-1:0] build_host_pulse_word(
        input logic [ACT_WIDTH-1:0]         pulse_num,
        input logic [WORD_RSVD_WIDTH-1:0]   pulse_width,
        input logic [WEIGHT_ADDR_WIDTH-1:0] parallel_addr
    );
        return pack_ann_word(pulse_num, parallel_addr) | WORD_WIDTH'(pulse_width);
    endfunction

    // Extract the PROG / ERASE pulse count from host_data[31:24]
    function automatic logic [ACT_WIDTH-1:0] extract_pulse_num(logic [WORD_WIDTH-1:0] host_data);
        return word_data(host_data);
    endfunction

    // Extract the PROG / ERASE pulse width from host_data[7:0]
    function automatic logic [WORD_RSVD_WIDTH-1:0] extract_pulse_width(logic [WORD_WIDTH-1:0] host_data);
        return host_data[WORD_RSVD_WIDTH-1:0];
    endfunction

    // Extract data byte from host_data[31:24]
    function automatic logic [ACT_WIDTH-1:0] extract_data(logic [WORD_WIDTH-1:0] host_data);
        return word_data(host_data);
    endfunction

    // Extract packed address from host_data[23:8]
    function automatic logic [WEIGHT_ADDR_WIDTH-1:0] extract_address(logic [WORD_WIDTH-1:0] host_data);
        return word_addr(host_data);
    endfunction

    // Deprecated stub: command comes from host_cmd port; always returns HIZ
    function automatic logic [2:0] extract_cmd(logic [WORD_WIDTH-1:0] host_data);
        return CMD_HIZ;
    endfunction

endpackage
