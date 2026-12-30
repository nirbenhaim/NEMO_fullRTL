# ANN Accelerator Controller for a Y-Flash Memristor Array

A SystemVerilog hardware controller that programs, erases, reads (with an
expected-weight compare), and runs inference on an Analog Neural Network (ANN) implemented on a **Y-Flash
memristor crossbar**. The controller bridges a host (via a parallel interface)
to the analog ANN core and an on-chip input buffer, generating the precise
pulse trains required for in-memory computing.

> **Technion VLSI Laboratory Project**
> Team: **Mohammad Abu Ammar** & **Lana Bakrieh** · Supervisor: **Nir Ben-Haim**

---

## 1. Overview

The design implements a host-driven controller (`ann_controller`) that decodes
5 commands and drives a Y-Flash array through the WL / BL mux selectors
(`sel_WL[255:0]`, `sel_BL[255:0]`) and a 3-bit cell mode (`pulses[2:0]` =
s2 s1 s0, common to every cell). It also outputs `analog_data_clk`, the
clock for the analog section: the inverted core clock, running only while
the mode is not HIZ (one rising edge per mode cycle, in the middle of the
data), low otherwise. It comes from the glitch-free gate
`rtl/Controller/analog_clk_gate.sv` (replace with the library clock-gating
cell for synthesis).

Commands:

| Command | Code (`cmd[2:0]`) | Action |
|---------|-------------------|--------|
| `CMD_HIZ`   | `000` | Idle / high-Z, no pulses |
| `CMD_READ`  | `001` | Read a weight from the memristor and compare it with the expected weight in the payload (`read_match`) |
| `CMD_PROG`  | `010` | Program a weight at an address (`pulse_num` PROG pulses of `pulse_width` cycles) |
| `CMD_ERASE` | `011` | Erase a weight at an address (`pulse_num` ERASE pulses of `pulse_width` cycles) |
| `CMD_INF`   | `100` | Collect the 256-entry input vector, run the bit-serial inference (16 column positions × 8 planes, MSB first) |

`PROG` and `ERASE` take the pulse count and the pulse width from their own host
frame, both latched when the command is accepted: `host_data[31:24]` =
`pulse_num[7:0]` (1..255 pulses) and `host_data[7:0]` = `pulse_width[7:0]` (1..255 clk cycles per
pulse, shared by PROG and ERASE; 25.5 µs at 10 MHz). `pulse_num = 0` or
`pulse_width = 0` means the command is ignored (no pulse, never busy). Both
run one shared sub-FSM (`PE_HIZ → PE_SELECT → PE_PULSE → PE_WAIT_ACK →
PE_COMPLETE`) and differ only in the pulse code.
There is no on-chip verify or retry: verification is a host **READ-compare** of
a single cell. The READ payload's low 4 bits carry the expected weight and the
controller returns `read_match = (weight_read_data == expected)`. A READ holds
mode READ until the core answers `op_done` (watchdog `OP_DONE_TIMEOUT`).

Selectors (Rev 8): the core is a 256 × 256 cell array, `sel_WL` bit =
SA·16 + ROW and `sel_BL` bit = PE·64 + COL. PROG / ERASE / READ select one
cell (one-hot WL and BL, held for the whole operation; set while the mode is
still HIZ, released after it). INF puts the current bit-plane of the 256 input
words on `sel_WL` (row k ← word k, b7 first) and columns k, 16+k, 32+k, 48+k of
every PE on `sel_BL`; the mode stays INF for the whole sweep.

INF timing (corrected 2026-12-14): one ADC conversion takes one clock cycle,
and the adder tree one more. Each bit-plane is on the rows for one cycle
(`TINF = 1`); the tree samples it in the next cycle while the next plane
converts. The 16:1 column muxes in front of the ADCs are selected by `sel_COL_MUX[15:0]`
(one-hot, common to all 16 ADCs): bit k = mux input k = columns k, 16+k, 32+k,
48+k of every PE (0,16,32,48 → 1,17,33,49 → … → 15,31,47,63). It switches on
the same edge as the INF columns on `sel_BL` and is 0 outside INF.

The system clock `clk` is supplied from an external source (pad / FPGA).

## 2. Architecture

Three RTL blocks compose the system (see `tb/Controller/tb/parallel_interface_controller_integration_tb.sv`):

```
        host_data[31:0], host_cmd[2:0]
                  │
        ┌─────────▼──────────┐
        │ parallel_interface │  decodes packed host word → data/address/cmd/valid
        └─────────┬──────────┘
                  │ valid, data[7:0], address[15:0] {PE,SA,ROW,COL}, cmd[2:0]
        ┌─────────▼──────────┐   pulses[2:0], sel_WL, sel_BL, sel_COL_MUX, analog_data_clk
        │   ann_controller   │ ───────────────────────────────────────►  ANN / Y-Flash core
        │  (main + sub-FSMs) │ ◄─── op_done, weight_read_data[3:0] ───────
        └─────────┬──────────┘
                  │ buf_reg_add/ctrl, buf_read_write, buf_bit_sel, buf_data_out
                  │ ▲ data_lanes[255:0] (→ sel_WL during INF)
        ┌─────────▼─┴────────┐
        │   input_buffer     │  256×8 storage; 256 bit-serial lanes for inference
        └────────────────────┘
```

| Module | File | Role |
|--------|------|------|
| `ann_controller` | `rtl/Controller/controller.sv` | Top-level FSM (7 states + shared PROG/ERASE sub-FSM), pulse generation, READ compare |
| `parallel_interface` | `rtl/Parallel_Interface/parallel_interface.sv` | Host word decode, reserved-bits/range validation, `valid` generation |
| `input_buffer` | `rtl/Input_Buffer/input_buffer.sv` | 256×8-bit buffer; full-byte read port, 256 bit-serial `data_lanes` for compute |
| `ann_arch_pkg` | `rtl/common/ann_arch_pkg.sv` | Array geometry (4 PE × 16 SA × 16×64), packed address & 32-bit word format — single source of truth |
| `controller_pkg` | `rtl/Controller/controller_pkg.sv` | States, pulse-train parameters & helpers |
| `parallel_interface_pkg` | `rtl/Parallel_Interface/parallel_interface_pkg.sv` | `cmd_t`, host-word pack/unpack |
| `input_buffer_pkg` | `rtl/Input_Buffer/input_buffer_pkg.sv` | Buffer sizes, `CTRL_*` encodings |

## 3. Repository Layout

```
rtl/           RTL: Controller/, Parallel_Interface/, Input_Buffer/, common/
tb/            Testbenches + file_list/ + do/waves/ per module
scripts/       run_sim.py (automation), extract_digits_to_csv.py (INF stimulus)
target/        Generated reports/logs (Controller/: prog_erase/, read/, inf/)
docs/          Block diagrams, user manual (LaTeX → PDF), verification catalog & runbooks
               (`docs/verification/`: TESTBENCH_CATALOG, REGULAR/WAVE runbooks)
report/        Final report and reference papers
```

## 4. Prerequisites

| Tool | Version used | Notes |
|------|--------------|-------|
| ModelSim / QuestaSim ASE | Intel FPGA 17.0 | `vlog` + `vsim` must be on `PATH`. Default path in `run_sim.py`: `/c/intelFPGA_lite/17.0/modelsim_ase/win32aloem` |
| Python | 3.8+ | For `scripts/run_sim.py` and dataset extraction |
| Python packages | see `requirements.txt` | `numpy`, `scikit-learn` (only for `extract_digits_to_csv.py`) |

## 5. Clone & Setup

```bash
# 1. Clone
git clone <your-repo-url> ann-accelerator-controller
cd ann-accelerator-controller

# 2. (Optional) Python venv for the helper scripts
python -m venv .venv
source .venv/Scripts/activate      # Windows Git Bash
# source .venv/bin/activate        # Linux / macOS
pip install -r requirements.txt

# 3. Make ModelSim visible (Git Bash on Windows example)
export PATH="/c/intelFPGA_lite/17.0/modelsim_ase/win32aloem:$PATH"
vlog -version    # sanity check
```

## 6. Step-by-Step Execution

All commands are run from the **project root** and use the automation script.

### 6.1 List everything available
```bash
python scripts/run_sim.py list
```

### 6.2 Compile (RTL or full verification set)
```bash
# RTL only
python scripts/run_sim.py compile -m Controller -t rtl

# Verification (RTL + testbenches)
python scripts/run_sim.py compile -m Controller -t verif
```

### 6.3 Run a single testbench (batch / console)
```bash
python scripts/run_sim.py sim -m Controller -tb controller_prog_erase_tb
```

### 6.4 Run with the ModelSim GUI + waveforms
A `--do-file` automatically opens the GUI and loads the wave layout. Use the
`*_waves_tb` wrapper TB together with its `.do` script:
```bash
python scripts/run_sim.py sim -m Controller \
  -tb controller_inf_buffer_flow_tb_waves_tb \
  --do-file tb/Controller/do/waves/controller_inf_buffer_flow_tb_waves.do
```

### 6.5 Run all testbenches for a module (logs to `target/`)
```bash
python scripts/run_sim.py run_all -m Controller
python scripts/run_sim.py run_all -m Input_Buffer -m Parallel_Interface
```

### 6.6 Clean generated artifacts
```bash
python scripts/run_sim.py clean -a          # work/ + target/ outputs
python scripts/run_sim.py clean -w          # work/ only
python scripts/run_sim.py clean -t -m Controller
```

### 6.7 (Optional) Generate inference stimulus
```bash
python scripts/extract_digits_to_csv.py     # writes digits_8x8_dataset.csv
```

## 7. Available Testbenches

Full descriptions, batch commands, and wave/GUI commands:
[`docs/verification/TESTBENCH_CATALOG.md`](docs/verification/TESTBENCH_CATALOG.md),
[`REGULAR_TESTBENCH_RUNBOOK.md`](docs/verification/REGULAR_TESTBENCH_RUNBOOK.md),
[`WAVE_TESTBENCH_RUNBOOK.md`](docs/verification/WAVE_TESTBENCH_RUNBOOK.md).

| Module | Testbenches |
|--------|-------------|
| **Controller** | `controller_prog_erase_tb`, `parallel_interface_controller_integration_tb`, `controller_inf_buffer_flow_tb`, `controller_host_read_reorder_tb` |
| **Input_Buffer** | `input_buffer_bit_serial_tb`, `input_buffer_reset_behavior_tb`, `input_buffer_full_overwrite_tb` |
| **Parallel_Interface** | `parallel_interface_extract_tb` |

## 8. Key Parameters

Architecture (from `ann_arch_pkg`, matches `nemo_top_wrapper.sv` and the
`Drawing_16x64_SA` architecture):

| Parameter | Value | Meaning |
|-----------|-------|---------|
| `NUM_PE` | 4 | PEs per core: PE 0, 1, 2, 3 |
| `NUM_SA` | 16 | Sub-arrays per PE: SA 0, 1, …, 15 (stacked along the input dimension) |
| `SA_ROWS` × `SA_COLS` | 16 × 64 | Y-Flash sub-array size: ROW 0, 1, …, 15 and COL 0, 1, …, 63. All indices count from 0 (PE 1 is the second PE) |
| `ANN_WEIGHT_WIDTH` | 4 | Weight precision |
| `ACT_WIDTH` | 8 | INT8 activations, applied bit-serially, MSB first (b7 → b0) per column position |
| `NUM_COL_POS` / `COL_SEL_WIDTH` | 16 / 4 | Column positions swept per inference; `col_sel` width |
| `NUM_WL` / `NUM_BL` | 256 / 256 | Row / column selectors: WL bit = SA·16 + ROW, BL bit = PE·64 + COL |
| `WEIGHT_ADDR_WIDTH` | 16 | `{pe[15:14], sa[13:10], row[9:6], col[5:0]}` |
| `INPUT_VECTOR_LEN` / `BUFFER_SIZE` | 256 | Input-buffer depth = bit-serial lanes (entry i → SA i/16, row i%16) |

Host word (32 bits): `[31:24]` data byte, `[23:8]` packed
address, `[7:0]` reserved (must be 0). In PROG / ERASE frames `[31:24]` is
`pulse_num` and `[7:0]` is `pulse_width`. The SPI frame adds `cmd[2:0]` below it.

Controller (`controller_pkg` / `ann_controller` parameters). `TINF`,
`PULSE_GAP` and the watchdog timeouts are
exposed as `nemo_top_wrapper` parameters and passed to `ann_controller`. The
PROG/ERASE pulse count and pulse width are not parameters: they are fields of
the PROG / ERASE host frame, `pulse_num[7:0]` (`PULSE_NUM_WIDTH = 8`; 1..255 pulses) and
`pulse_width[7:0]` (`PULSE_WIDTH_WIDTH = 8`; 1..255 clk cycles), 0 = command
ignored. (The `TPROG` / `TERASE` parameters, placeholders 5 / 2, were removed
on 2026-12-15.)

| Parameter | Value | Meaning |
|-----------|-------|---------|
| `ADDR_WIDTH` | 16 | Must equal `WEIGHT_ADDR_WIDTH` |
| `WEIGHT_WIDTH` | 4 | Weight width (`weight_read_data`, expected weight in the READ payload) |
| `TINF` | 1 | INF plane hold = one ADC conversion (one clock cycle; was 8) |
| `T_INF_STEP` / `T_COL_BND` / `T_INF_COLUMN` | 1 / 10 / 18 | Bit-step (pipelined: `tree_start` in the cycle after the plane), column boundary (tree tail 1 + shift 1 + activation 2 + write-back 4 + column advance 2) and column length (8 × 1 + 10) in cycles |
| `T_INF_COMPUTE` | 289 | `S_COMPUTE` length = 1 lane-register preload (`T_INF_PRE`) + 16 × 18 (was 1185 with an 8-cycle ADC) |
| `PULSE_GAP` | 1 | HIZ cycles between PROG / ERASE pulses |
| `OP_DONE_TIMEOUT` | 4096 | Max clk cycles waiting for `op_done` before aborting (`op_timeout`) |
| `COLLECT_TIMEOUT` | 2^20 | Max clk cycles between INF pixel beats before aborting (`op_timeout`) |

Status outputs: `op_timeout` is sticky until the next accepted command;
`read_data`/`read_match`/`read_done`/`read_addr` return the weight sampled with
`op_done` at the end of a READ, whether it equals the expected weight from the
READ payload, and the READ address. In
`nemo_top_wrapper` the MISO response after a READ is
`{match, 7'h00, addr[15:0], data[7:0], error, busy, read_valid}`, where `error`
is `op_timeout` only.

## 9. Authors & License

Developed by **Mohammad Abu Ammar** and **Lana Bakrieh** under the supervision of
**Nir Ben-Haim**, Technion VLSI Laboratory. See `LICENSE` for usage terms.
