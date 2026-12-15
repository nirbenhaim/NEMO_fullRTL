# Regular Testbench Runbook

This runbook lists **batch** testbenches (top-level `*_tb` modules that are **not** `*_waves_tb` wrappers). Each entry gives the **compile** command and **run** command using [`scripts/run_sim.py`](../../scripts/run_sim.py).

**Notes**

- `sim` **recompiles verification** for the module before launching ModelSim in **batch** mode (`vsim -c`) unless you pass GUI options.
- For **GUI + waveforms**, use the [Wave Testbench Runbook](WAVE_TESTBENCH_RUNBOOK.md) (`*_waves_tb` + `--do-file`).
- **Run every regular test** for a module:  
  `python scripts/run_sim.py run_all -m <Module>`  
  Logs: `target/<Module>/<testbench>_log.txt`

**Compile (per module, verification includes RTL dependencies)**

```bash
python scripts/run_sim.py compile -m Controller -t verif
python scripts/run_sim.py compile -m Input_Buffer -t verif
python scripts/run_sim.py compile -m Parallel_Interface -t verif
```

---

## Controller

**Compile:** `python scripts/run_sim.py compile -m Controller -t verif`

**Run all regular Controller tests:** `python scripts/run_sim.py run_all -m Controller`

### `controller_prog_erase_tb`

- **Tests:** PROG / ERASE with the external `pulse_num` count and `pulse_width` width, driven directly on the controller (`pulse_width` = 3 for PROG, 4 for ERASE, plus the extremes 1 and 255; non-default `PULSE_GAP = 2`): pulse count, width = `pulse_width` and gap, train length `N*T + (N-1)*G`, one-hot `sel_WL` / `sel_BL` at the cell, no READ pulse, sub-FSM `PE_HIZ → PE_SELECT → PE_PULSE → PE_WAIT_ACK → PE_COMPLETE → S_IDLE`; `pulse_num = 0` or `pulse_width = 0` ignored; `pulse_num` and `pulse_width` latched at accept; `op_done` handshake; watchdog abort / `op_timeout`.
- **Report:** `target/Controller/prog_erase/controller_prog_erase_report.txt`
- **Run:** `python scripts/run_sim.py sim -m Controller -tb controller_prog_erase_tb`

### `parallel_interface_controller_integration_tb`

- **Tests:** PI + `ann_controller` + input buffer integration.
- **Run:** `python scripts/run_sim.py sim -m Controller -tb parallel_interface_controller_integration_tb`

### `controller_inf_buffer_flow_tb`

- **Tests:** INF host-packet flow into `input_buffer`: shows data-load writes during collect phase, row0 content evolution, and bit-serial `D0..D7` output once compute starts; every cycle of the 289-cycle `S_COMPUTE` (1 lane preload + 16 × 18, 1-cycle pipelined bit-steps, mode INF throughout) is compared with a schedule model, including `sel_WL` = lanes, the `sel_BL` column groups and the one-hot `sel_COL_MUX`.
- **Output:** `target/Controller/inf/controller_inf_buffer_flow_tb_log.txt` (single merged log + TB report).
- **Run:** `python scripts/run_sim.py sim -m Controller -tb controller_inf_buffer_flow_tb`

### `controller_host_read_reorder_tb`

- **Tests:** Program 8 weights at 8 addresses via PI (weight `w` programmed with `pulse_num = w`), then host `CMD_READ` in permuted order with the expected weight in the payload; mock memristor matrix addressed by the one-hot `sel_WL` / `sel_BL`, READ held until `op_done`, `weight_read_data` / `read_match = 1` checks, plus one READ with a wrong expected weight (`read_match = 0`).
- **Report:** `target/Controller/read/controller_host_read_reorder_report.txt`
- **Run:** `python scripts/run_sim.py sim -m Controller -tb controller_host_read_reorder_tb`

---

## Input_Buffer

**Compile:** `python scripts/run_sim.py compile -m Input_Buffer -t verif`

**Run all regular Input_Buffer tests:** `python scripts/run_sim.py run_all -m Input_Buffer`

**Outputs:** `target/input_buffer/<testbench>_log.txt` — one file: ModelSim transcript, then `// TB REPORT` moved to the **last** lines by `run_sim.py`.

### `input_buffer_bit_serial_tb`

- **Tests:** Bit-serial `D0..D7` / `bit_sel` behavior.
- **Run:** `python scripts/run_sim.py sim -m Input_Buffer -tb input_buffer_bit_serial_tb`
- **Output:** `target/input_buffer/input_buffer_bit_serial_tb_log.txt` (merged log + TB report)

### `input_buffer_reset_behavior_tb`

- **Tests:** Reset behavior during load and bit-serial phases.
- **Run:** `python scripts/run_sim.py sim -m Input_Buffer -tb input_buffer_reset_behavior_tb`
- **Output:** `target/input_buffer/input_buffer_reset_behavior_tb_log.txt` (merged log + TB report)

### `input_buffer_full_overwrite_tb`

- **Tests:** Fill all 64 buffer entries, dump rows, then overwrite 10 new pixels (addr `0..9`) and dump rows after each write to visualize replacement behavior.
- **Run:** `python scripts/run_sim.py sim -m Input_Buffer -tb input_buffer_full_overwrite_tb`
- **Output:** `target/input_buffer/input_buffer_full_overwrite_tb_log.txt` (merged log + TB report)

---

## Parallel_Interface

**Compile:** `python scripts/run_sim.py compile -m Parallel_Interface -t verif`

**Run all regular Parallel_Interface tests:** `python scripts/run_sim.py run_all -m Parallel_Interface`

### `parallel_interface_extract_tb`

- **Tests:** Decode of `host_data` → `data` / `address` / `cmd` for representative patterns.
- **Run:** `python scripts/run_sim.py sim -m Parallel_Interface -tb parallel_interface_extract_tb`

---

## Discover testbench names

```bash
python scripts/run_sim.py list
```
