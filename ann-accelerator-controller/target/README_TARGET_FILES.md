# Target File Descriptions

This file gives a short description of each generated artifact under `target/`: what it validates and how the testbench produces the result.

**Batch sim logs:** `target/**/<testbench>_log.txt` files are ModelSim transcripts from `run_sim.py`. They are **not** meant to live in the repo (see root `.gitignore`); functional outputs below are the durable reports.

## `target/Controller`

- `tb_pi_controller_integration.txt`  
  Parallel-interface to controller integration report. It verifies host payload decode (`cmd/data/address`) and that downstream controller behavior matches decoded traffic.

## `target/Controller/prog_erase`

- `controller_prog_erase_report.txt`  
  PROG/ERASE report from `controller_prog_erase_tb`. It drives the controller directly with the external `pulse_num` count and `pulse_width` width (non-default `PULSE_GAP`) and checks pulse count, width = `pulse_width` (including 1 and 255), gap and train length, the one-hot `sel_WL` / `sel_BL`, the `pe_state` sub-FSM sequence, `pulse_num = 0` / `pulse_width = 0` (command ignored), latching at accept, the `op_done` handshake and the watchdog / `op_timeout` path. Ends with a pass/fail summary.

## `target/Controller/read`

- `controller_host_read_reorder_report.txt`  
  From `controller_host_read_reorder_tb`: programmed weights and addresses (weight `w` programmed with `pulse_num = w`), then out-of-order host `CMD_READ` transactions carrying the expected weight, with expected packet, the `sel_WL` / `sel_BL` bits during READ (held until `op_done`), mock memristor read data and `read_match` per step, plus one READ with a wrong expected weight (`read_match = 0`).

## `target/Controller/inf`

- `controller_inf_buffer_flow_tb_log.txt`  
  INF buffer-flow trace from `controller_inf_buffer_flow_tb`: host INF packet fields, collect-phase writes into the input buffer (row snapshots), and observed bit-serial `D0..D7` values once compute starts; the 289-cycle `S_COMPUTE` (1 lane preload + 16 × 18) is compared cycle by cycle with a schedule model. Ends with a TB summary block.

## `target/input_buffer`

For Input_Buffer testbenches, `run_sim.py` writes one file per run: `<testbench>_log.txt`. It contains the full ModelSim transcript plus a `// TB REPORT` block (summary + RESULT). The script moves that block to the **very end** of the file so it appears after the ModelSim `$finish` trailer.

## `target/Parallel_Interface`

(Parallel_Interface batch tests write `parallel_interface_extract_tb_log.txt` when run; that transcript pattern is gitignored.)

