# Testbench Catalog

This file lists the testbenches currently present in the project and what each one checks.

**Batch compile/run commands** for each regular top-level testbench: [Regular Testbench Runbook](REGULAR_TESTBENCH_RUNBOOK.md).

**GUI + waveform runs** (`*_waves_tb` + `--do-file`): [Wave Testbench Runbook](WAVE_TESTBENCH_RUNBOOK.md).

## Controller testbenches

- `controller_prog_erase_tb`
  - PROG / ERASE with the external `pulse_num` count and `pulse_width` width, driven directly on the controller's parallel-interface side; the testbench drives `pulse_width` = 3 for PROG and 4 for ERASE, and the DUT uses a non-default `PULSE_GAP = 2`.
  - PROG with `pulse_num` = 1, 4, 255 (width 3) and 2 pulses of width 255, ERASE with 1, 3 (width 4) and 3 pulses of width 1: pulse count, width = `pulse_width`, gap, train length `N*T + (N-1)*G`, `sel_WL` / `sel_BL` one-hot at the cell (bits SA·16+ROW / PE·64+COL), no READ pulse, sub-FSM `PE_HIZ → PE_SELECT → PE_PULSE → PE_WAIT_ACK → PE_COMPLETE → S_IDLE`.
  - `pulse_num = 0` or `pulse_width = 0` ignored (never busy, no pulse); `pulse_num` and `pulse_width` latched at accept; `op_done` handshake in `PE_SELECT` / `PE_WAIT_ACK`; watchdog abort sets `op_timeout`, cleared by the next accepted command.
  - Report under `target/Controller/prog_erase/controller_prog_erase_report.txt`.

- `parallel_interface_controller_integration_tb`
  - Integration of `parallel_interface` + `ann_controller` + `input_buffer`.
  - Checks command path, pulse response, and busy/idle behavior.

- `controller_inf_buffer_flow_tb`
  - INF-focused integration trace: host `CMD_INF` packet stream, collect-phase writes into the input buffer, then all 289 `S_COMPUTE` cycles (1 lane preload + 16 columns × (8 bit-steps × 1 + 10)) compared with a schedule model: `col_sel` / `sel_BL` (columns k, 16+k, 32+k, 48+k of every PE) held per column (0..15), `sel_COL_MUX` = one-hot column position, planes MSB first (b7..b0) on `sel_WL`, `pulses` (INF for the whole sweep), `tree_start` (the cycle after each 1-cycle plane), `dsa_clear` (per column), `data_lanes` (registered, 1-cycle latency), `compute_done`; `inf_start` at the last pixel.
  - Report under `target/Controller/inf/controller_inf_buffer_flow_tb_log.txt`.

- `controller_host_read_reorder_tb`
  - Programs eight 4-bit weights at eight distinct ANN addresses through the PI (weight `w` with `pulse_num = w`), then issues `CMD_READ` for those cells in a non-sequential order with the expected weight in the payload and checks `read_match = 1`; one final READ with a wrong expected weight checks `read_match = 0`.
  - Report under `target/Controller/read/controller_host_read_reorder_report.txt`: programmed map, each host READ command (packet hex), and DUT READ-mode samples (`pulses`, `sel_WL` / `sel_BL` bits, mock `weight_read_data`, `read_match`).

## Input_Buffer testbenches

- `input_buffer_bit_serial_tb`
  - Verifies bit-serial output on `D0..D7` for each `bit_sel` (the buffer is order-agnostic; the controller drives MSB first).
  - Checks first group (addr 0..7) and second group (addr 8..15).

- `input_buffer_reset_behavior_tb`
  - Verifies reset during data load and during bit-serial output, including post-reset buffer state.

## Parallel_Interface testbenches

- `parallel_interface_extract_tb`
  - Verifies extraction/decoding of `data` (MSB byte), `address` (from ann tail), and `cmd` (`host_cmd`) for representative host patterns.

## Wave wrapper testbenches (`*_waves_tb`)

These wrapper benches instantiate existing benches for wave viewing and do not introduce new functional checks.

### Controller wrappers
- `parallel_interface_controller_integration_tb_waves_tb` -> wraps `parallel_interface_controller_integration_tb`
- `controller_inf_buffer_flow_tb_waves_tb` -> wraps `controller_inf_buffer_flow_tb`

### Input_Buffer wrappers
- `input_buffer_bit_serial_tb_waves_tb` -> wraps `input_buffer_bit_serial_tb`
- `input_buffer_reset_behavior_tb_waves_tb` -> wraps `input_buffer_reset_behavior_tb`
