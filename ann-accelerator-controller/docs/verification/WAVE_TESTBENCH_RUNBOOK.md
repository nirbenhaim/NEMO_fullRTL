# Wave Testbench Runbook

This runbook lists wave-oriented testbenches (`*_waves_tb`), what they cover, and commands to compile and launch with ModelSim waveforms.

For **batch** (non-wave) top-level testbenches, see [Regular Testbench Runbook](REGULAR_TESTBENCH_RUNBOOK.md).

## Controller

### `parallel_interface_controller_integration_tb_waves_tb`
- **Tests:** Integration of PI + controller + input buffer paths.
- **Waves:** include the shared PROG/ERASE sub-FSM (`pe_state`), the latched pulse count (`pe_num_reg`) and the remaining-pulse counter (`pe_left`).
- **Compile:** `python scripts/run_sim.py compile -m Controller -t verif`
- **Run (wave):** `python scripts/run_sim.py sim -m Controller -tb parallel_interface_controller_integration_tb_waves_tb --do-file tb/Controller/do/waves/parallel_interface_controller_integration_tb_waves.do`

### `controller_inf_buffer_flow_tb_waves_tb`
- **Tests:** INF data-collection to input-buffer flow, compute start after the 256th pixel, the 1921-cycle `S_COMPUTE` (1 lane preload + 16 × 120) (one INF pulse of `TINF = 8` cycles per 14-cycle bit-step), and bit-serial `D0..D7` activity.
- **Compile:** `python scripts/run_sim.py compile -m Controller -t verif`
- **Run (wave):** `python scripts/run_sim.py sim -m Controller -tb controller_inf_buffer_flow_tb_waves_tb --do-file tb/Controller/do/waves/controller_inf_buffer_flow_tb_waves.do`

## Input_Buffer

### `input_buffer_bit_serial_tb_waves_tb`
- **Tests:** Bit-serial `D0..D7` output behavior over selected address groups.
- **Waves:** TB `tb_captured_din_0..7` latch each `data_in` after each write; first load fills buffer `0..7`, second load overwrites the same eight traces with `8..15`. Also includes `tb_pi_load_trigger` (load enable) and `tb_load_pixel_count` (0..8). DUT waves: clock/reset and bit-serial (`bit_sel`, `D0..D7`) only.
- **Compile:** `python scripts/run_sim.py compile -m Input_Buffer -t verif`
- **Run (wave):** `python scripts/run_sim.py sim -m Input_Buffer -tb input_buffer_bit_serial_tb_waves_tb --do-file tb/Input_Buffer/do/waves/input_buffer_bit_serial_tb_waves.do`

### `input_buffer_reset_behavior_tb_waves_tb`
- **Tests:** Reset-focused behavior while loading data and while in bit-serial compute (`D0..D7`), including post-reset buffer-clear checks.
- **Waves:** DUT clock/reset, control/data path (`reg_ctrl`, `buf_read_write`, `buf_reg_add`, `bit_sel`, `data_in`, `buf_data`, `ready`), bit-serial outputs (`D0..D7`), plus TB helpers (`tb_pi_load_trigger`, `tb_load_pixel_count`).
- **Compile:** `python scripts/run_sim.py compile -m Input_Buffer -t verif`
- **Run (wave):** `python scripts/run_sim.py sim -m Input_Buffer -tb input_buffer_reset_behavior_tb_waves_tb --do-file tb/Input_Buffer/do/waves/input_buffer_reset_behavior_tb_waves.do`
