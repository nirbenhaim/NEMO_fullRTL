# Whole-chip simulation per mode

One Questa run per mode of the full chip: the wrapper, the controller, the 16
Digital RTL chains (`addr_tree_Nir_flow` → `dsa` → `act_sat`) and a behavioral
model of the analog side. Each run checks itself and saves a waveform.

The analog side is a model (`full_yflash_array_model` in
`tb/timing_doc/full_chip_models.sv`, plus the `op_done` block in the test
bench). It drives the signals the analog core will drive:

- `weight_read_data`: the selected cell
- the 256 ADC codes: min(Σ weight × pixel bit, 127) per SA and ADC
- `op_done`: a 1-cycle pulse in the 2nd cycle of the set-up and ack waits, and
  in the 4th READ cycle

The test bench itself drives only the chip pads (SPI, `rst_n`).

## Run

From the repository root:

```
python tb/full_chip/run_modes.py              # all modes, about 1 minute
python tb/full_chip/run_modes.py prog read    # some modes
```

| Mode | What runs | Main checks |
|---|---|---|
| `prog` | PROG of PE 1, SA 2, ROW 5, COL 7: 3 pulses of 5 cycles | frame fields, pulse count, width and gaps, only `sel_WL[37]` / `sel_BL[71]` on, one `analog_data_clk` edge per pulse cycle, cell 0 → 3 |
| `erase` | ERASE of the same cell: 2 pulses of 2 cycles | as PROG, cell 3 → 1 |
| `read` | READ with expected weight 1, then 2 | `read_done`, `read_data`, `read_match`, and the answer in the next MISO frame |
| `inf` | INF, weight set A, pixel p = p | 257 frames accepted, 288 INF cycles, `sel_WL` / `sel_BL` / `sel_COL_MUX` in every cycle, strobe counts and latencies of all 16 chains, 256 outputs = reference (out[o] = o, out[71] = 108), SPI readback |
| `inf_random` | INF, sparse random weights, PE 3 / SA 15 all 15, random 4-bit pixels | as `inf`, with ADC clipping |

## See the results (no need to run anything)

The results of the last run are committed in `out/`.

### Pass / fail

1. Open `out/summary.txt`: one line per mode, e.g. `RESULT prog PASS 10/10`.
2. For the details of a mode, open `out/<mode>_log.txt` (e.g. `out/prog_log.txt`).
3. Search for `CHECK`: each line says PASS or FAIL with the values it compared.

### Waveforms in Questa, from a terminal

1. Open a terminal in the repository folder `NEMO_RTL` (in VS Code: Ctrl+`).
   From another terminal, `cd` there first; keep the quotes, the path has spaces:
   ```
   cd "<path to>/NEMO_RTL"
   ```
2. Open one mode with the command from the table:

   | Mode | Command |
   |---|---|
   | PROG | `vsim -view tb/full_chip/out/prog.wlf -do tb/full_chip/out/wave_prog.do` |
   | ERASE | `vsim -view tb/full_chip/out/erase.wlf -do tb/full_chip/out/wave_erase.do` |
   | READ | `vsim -view tb/full_chip/out/read.wlf -do tb/full_chip/out/wave_read.do` |
   | INF | `vsim -view tb/full_chip/out/inf.wlf -do tb/full_chip/out/wave_inf.do` |
   | INF, random data | `vsim -view tb/full_chip/out/inf_random.wlf -do tb/full_chip/out/wave_inf_random.do` |

3. Questa opens with the Wave window set up: the signals in 8 groups, zoomed
   to where the mode happens, and named cursors at the bottom (accept,
   pulse0, pulse1, ...) that you can click to jump to.
4. For another mode, close Questa and run the next command from the table.

### Waveforms from the Questa GUI, if it is already open

1. In the Transcript window, go to the repository folder (forward slashes,
   braces because of the spaces):
   ```
   cd {<path to>/NEMO_RTL}
   ```
2. Open the waveform and its layout:
   ```
   dataset open tb/full_chip/out/prog.wlf
   do tb/full_chip/out/wave_prog.do
   ```
3. Before the next mode: File -> Close Dataset, then step 2 with the new name.

### Moving around in the Wave window

- Zoom Full: toolbar magnifier, or `F` with the Wave window selected; zoom in / out with `I` / `O`.
- `+` next to a group expands it.
- Any other signal: drag it from the Objects window into the Wave window (every signal of the design is saved).
- Right-click a signal -> Radix to change hex / unsigned / binary.

## What the wave layout shows

The layout groups the signals in the order the data moves:

1. Chip pads: host SPI
2. Wrapper: SPI frame to command
3. Wrapper: input buffer
4. Controller
5. Analog interface (wrapper ↔ analog core): `pulses`, `analog_data_clk`,
   `sel_WL`, `sel_BL`, `sel_COL_MUX`, `op_done`, `weight_read_data`, with
   decoded helpers (lowest set bit, bits on, INF bit-plane and column)
6. Analog model: the PROG / ERASE / READ cell, the 16 ADC codes of tree 4
7. Digital RTL: strobes, tree 4 sum / accumulator / activation, all 16 chains
8. Wrapper: output buffer and MISO

Cursors mark the accept, each pulse, the last pixel and the readback. Every
signal of the design is logged, so anything else can be added from the
Objects window.
