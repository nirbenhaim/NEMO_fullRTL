# Whole-chip tests with saved waveforms

16 tests of the full chip: the wrapper, the controller, the 16 Digital RTL
chains (`addr_tree_Nir_flow` → `dsa` → `act_sat`) and a behavioral model of
the analog side. Each test is its own Questa run: it checks itself and saves a
waveform. **Last run: 16 of 16 tests pass, 376 of 376 checks.**

The analog side is a model (`full_yflash_array_model` in
`tb/timing_doc/full_chip_models.sv`, plus the `op_done` block in the test
bench). It drives the signals the analog core will drive:

- `weight_read_data`: the selected cell
- the 256 ADC codes: min(Σ weight × pixel bit, 127) per SA and ADC
- `op_done`: normally a 1-cycle pulse in the 2nd cycle of the set-up and ack
  waits and in the 4th READ cycle. The error tests also use "never", "set-up
  only" and "stuck high".

The test bench itself drives only the chip pads (SPI, `rst_n`).

## The tests

Open a test's waveform with its command, from the repository folder `NEMO_RTL`.

| Test | What it checks | Open the waveform |
|---|---|---|
| **Modes** | | |
| `prog` | PROG of one cell: 3 pulses × 5 cycles, weight 0 → 3 | `vsim -view tb/full_chip/out/prog.wlf -do tb/full_chip/out/wave_prog.do` |
| `erase` | ERASE of the same cell: 2 pulses × 2 cycles, weight 3 → 1 | `vsim -view tb/full_chip/out/erase.wlf -do tb/full_chip/out/wave_erase.do` |
| `read` | READ with expected weight 1 (match) and 2 (mismatch), answer over MISO | `vsim -view tb/full_chip/out/read.wlf -do tb/full_chip/out/wave_read.do` |
| `inf` | INF, weight set A, pixel p = p: all 256 outputs (out[71] = 108), SPI readback, PISO | `vsim -view tb/full_chip/out/inf.wlf -do tb/full_chip/out/wave_inf.do` |
| `inf_random` | INF with random sparse weights and 4-bit pixels, ADC clipping | `vsim -view tb/full_chip/out/inf_random.wlf -do tb/full_chip/out/wave_inf_random.do` |
| `piso` | INF set B, waveform zoomed on the PISO stream of the result | `vsim -view tb/full_chip/out/piso.wlf -do tb/full_chip/out/wave_piso.do` |
| **Errors** | | |
| `timeout_op_done` | `op_done` never comes: watchdog (4096 cycles) in PROG set-up, PROG ack and READ; error flag on MISO; cleared by the next command | `vsim -view tb/full_chip/out/timeout_op_done.wlf -do tb/full_chip/out/wave_timeout_op_done.do` |
| `timeout_collect` | host stops after 10 pixels: collection watchdog (2^20 cycles), then a good INF | `vsim -view tb/full_chip/out/timeout_collect.wlf -do tb/full_chip/out/wave_timeout_collect.do` |
| `bad_frames` | frames the chip must drop: reserved bits set, `pulse_num` / `pulse_width` = 0, HIZ | `vsim -view tb/full_chip/out/bad_frames.wlf -do tb/full_chip/out/wave_bad_frames.do` |
| `busy_frame` | a PROG and a READ arrive while a long PROG runs: both ignored | `vsim -view tb/full_chip/out/busy_frame.wlf -do tb/full_chip/out/wave_busy_frame.do` |
| `reset_mid` | `rst_n` during a PROG pulse train and during INF compute, then normal operation | `vsim -view tb/full_chip/out/reset_mid.wlf -do tb/full_chip/out/wave_reset_mid.do` |
| `op_done_high` | `op_done` stuck high (open question O1): READ lasts 1 cycle, PROG unaffected | `vsim -view tb/full_chip/out/op_done_high.wlf -do tb/full_chip/out/wave_op_done_high.do` |
| **Edge values** | | |
| `saturation` | weight saturation at 15 and 0; `pulse_width` 1 and 255; `pulse_num` 255 | `vsim -view tb/full_chip/out/saturation.wlf -do tb/full_chip/out/wave_saturation.do` |
| `inf_extremes` | INF with all weights 15 and pixels 255 (all outputs 255), and with zero inputs | `vsim -view tb/full_chip/out/inf_extremes.wlf -do tb/full_chip/out/wave_inf_extremes.do` |
| **Flow** | | |
| `full_flow` | PROG → READ → ERASE → READ → INF → INF in one run: state carried over, `result_valid`, irq | `vsim -view tb/full_chip/out/full_flow.wlf -do tb/full_chip/out/wave_full_flow.do` |
| `random` | 40 random PROG / ERASE / READ on random cells and 3 random INFs | `vsim -view tb/full_chip/out/random.wlf -do tb/full_chip/out/wave_random.do` |

Two checks record the current RTL behaviour rather than a requirement:

- `bad_frames`: a PROG / ERASE with `pulse_num` = 0 is ignored, but still
  clears a pending error flag, because the controller asserts `accept` for it.
- `op_done_high`: with `op_done` already high, a READ lasts 1 cycle (O1).

## See the results (no need to run anything)

The results of the last run are committed in `out/`.

### Pass / fail

1. Open `out/summary.txt`. It starts with a table of all tests (result,
   checks, what the test does). Below it, each test lists its steps and every
   check under its step.
2. For the full log of one test, open `out/<test>_log.txt`. Every check line
   says which test and step it belongs to, e.g.
   `CHECK PASS [timeout_op_done | READ, op_done never comes] no read_done (0)`.

### Waveforms in Questa, from a terminal

1. Open a terminal in the repository folder `NEMO_RTL` (in VS Code: Ctrl+`).
   From another terminal, `cd` there first; keep the quotes, the path has spaces:
   ```
   cd "<path to>/NEMO_RTL"
   ```
2. Run the command of the test from the table above.
3. Questa opens with the Wave window set up: the signals in 9 groups, zoomed
   to the main event of the test, and named cursors at the bottom that you can
   click to jump to. The top signal, **test step**, shows which step of the
   test is running at each moment.
4. For another test, close Questa and run its command.

### Waveforms from the Questa GUI, if it is already open

1. In the Transcript window, go to the repository folder (forward slashes,
   braces because of the spaces):
   ```
   cd {<path to>/NEMO_RTL}
   ```
2. Open the waveform and its layout, e.g. for `prog`:
   ```
   dataset open tb/full_chip/out/prog.wlf
   do tb/full_chip/out/wave_prog.do
   ```
3. Before the next test: File -> Close Dataset, then step 2 with the new name.

### Moving around in the Wave window

- Zoom Full: toolbar magnifier, or `F` with the Wave window selected; zoom in / out with `I` / `O`.
- `+` next to a group expands it.
- Any other signal: drag it from the Objects window into the Wave window (every signal of the design is saved).
- Right-click a signal -> Radix to change hex / unsigned / binary.

## Run the tests again

From the repository folder (about 1 minute for all 16):

```
python tb/full_chip/run_modes.py                   # all tests
python tb/full_chip/run_modes.py prog bad_frames   # some tests
python tb/full_chip/run_modes.py random --seed 7   # the random test with another seed
```

This rewrites the files in `out/`. `summary.txt` always lists all 16 tests:
the ones not run keep their last result.

## What the wave layout shows

The signals are grouped in the order the data moves:

0. Test: current test step, clk cycle, `op_done` model
1. Chip pads: host SPI, irq, `piso_out`
2. Wrapper: SPI frame to command, with `host_data` also split into its fields
   (`[31:24]` pulse_num / pixel / READ weight, `[23:22]` PE, `[21:18]` SA,
   `[17:14]` ROW, `[13:8]` COL, `[7:0]` pulse_width / reserved); open in every test
3. Wrapper: input buffer
4. Controller: states, accept, busy, READ result, column position, watchdog counter, error flag
5. Analog interface (wrapper ↔ analog core): `pulses`, `analog_data_clk`,
   `sel_WL`, `sel_BL`, `sel_COL_MUX`, `op_done`, `weight_read_data`, with
   decoded helpers (lowest set bit, bits on, INF bit-plane and column)
6. Analog model: the addressed cell, the 16 ADC codes of tree 4
7. Digital RTL: strobes, tree 4 sum / accumulator / activation, all 16 chains
8. Wrapper: output buffer, MISO response, PISO
