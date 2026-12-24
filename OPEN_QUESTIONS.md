# NEMO RTL – Open Questions (controller ↔ analog core)

Status as of 2026-12-15 (RTL Rev 8, 1-cycle ADC + `sel_COL_MUX` + `pulse_width` pad).

---

## Resolved by "Documentation of changes for NEMO at the ANN controller level and the wrapper"

| Earlier question | Decision (Rev 8) |
|---|---|
| Q1. Cell mode s0 / s1 / s2 | `pulses[2:0]` from the controller drives s2 s1 s0 of every WL / BL mux (`pulses[0]` = s0). It combines the host command with the pulse timing: PROG / ERASE = `pulse_num` pulses of `pulse_width` cycles (both in the SPI frame); READ = constant until `op_done`; INF = constant for the whole sweep; HIZ otherwise. `host_cmd` (SPI frame bits [2:0]) goes only to the controller and is no longer a top-level output. |
| Q2. SIPO or parallel interface | Parallel. The core is driven by `sel_WL[255:0]` (bit = SA·16 + ROW) and `sel_BL[255:0]` (bit = PE·64 + COL). `ann_core_word`, `ann_input_bits` and `col_sel` are removed. |
| Q3. Feb TO placeholders | Deleted: `pulse`, `set`, `rst_dsa`, `row_sel` (`s0_p/s1_p/s2_p`), `clk_sipo`, `cs`. |
| ADC conversion time | Corrected 2026-12-14: one ADC conversion = 1 clock cycle (was 8), plus 1 cycle for the adder tree. `TINF = 1`; a column is 8 + 10 = 18 cycles, one inference 1 + 16 × 18 = 289 compute cycles. |
| Column-mux select | 2026-12-14: new output `sel_COL_MUX[15:0]`, one-hot select of the 16:1 column muxes in front of the ADCs (common to all 16 ADCs). Bit k = columns k, 16+k, 32+k, 48+k. Same register as the INF columns on `sel_BL`; 0 outside INF. |
| PROG / ERASE pulse width | 2026-12-15: new pad bus `pulse_width[7:0]` (clk cycles, 1..255), shared by PROG and ERASE, latched with the command like `pulse_num`; 0 = command ignored. Replaces the `TPROG` / `TERASE` parameters (placeholders 5 / 2). |
| `pulse_num` / `pulse_width` pads | 2026-12-24 (branch `roman/spi-pulse-config`, to review with Nir): the 16 pads are removed. Both values travel in the PROG / ERASE SPI frame: `host_data[31:24]` = `pulse_num`, `host_data[7:0]` = `pulse_width` (the reserved-bits check stays for READ and INF). |
| O5. Analog clock `analog_data_clk` | Approved as built (2026-12-14): the inverted core clock, gated so it runs only while `pulses` is not HIZ (low in HIZ, including the gaps between PROG / ERASE pulses). One rising edge per mode cycle, in the middle of the data. Glitch-free latch-based gate (`analog_clk_gate.sv`; library clock-gating cell in synthesis). |

---

## Open (for the analog side)

### O1. `op_done`: level or pulse?

READ now holds mode READ until `op_done`, and the weight is sampled in the
cycle where `op_done` = 1. The controller treats `op_done` as a level sampled
while READ is on. If `op_done` is still high from an earlier operation when
the READ starts, the READ lasts only one cycle.

**Question:** does `op_done` go low at the start of each operation (or is it
a one-cycle pulse)? How many cycles after READ starts is `weight_read_data`
valid?

### O2. ADC holds its code during the tree cycle

INF bit-steps are pipelined, one cycle each: plane s is on `sel_WL` in cycle
s (the ADC converts it; `analog_data_clk` rises in the middle of cycle s),
and the adder tree takes the ADC codes in cycle s+1 (registered at the end
of cycle s+1), while plane s+1 is already converting.

**Question:** is the ADC output code of plane s valid by the end of cycle s
and held, unchanged, through the whole of cycle s+1 (an output register),
while the ADC converts plane s+1? If the code only appears later, or
changes during cycle s+1, the bit-step must be 2 cycles (`TINF = 2`).

### O3. Selector set-up time

- PROG / ERASE / READ: the selectors are set at least one cycle before the
  mode leaves HIZ, and released one cycle after it returns to HIZ.
- INF: `sel_BL` (column 0) is set one cycle before INF. `sel_WL` (plane b7)
  changes at the same edge as INF starts. Each later plane changes at a
  window boundary, with the mode still INF.

**Question:** is one clock (100 ns at 10 MHz) enough for the WL / BL muxes to
settle? Does the first plane need to be on the rows before the mode switches
to INF? With a 1-cycle ADC, every plane is on the rows for one cycle only,
and the ADC samples it half a cycle after it changes (rising edge of
`analog_data_clk`).

### O6. `sel_COL_MUX` format and READ

`sel_COL_MUX[15:0]` is one-hot (bit k = mux input k), common to all 16 ADCs, and
0 outside INF.

**Question:** does the column mux in front of the ADC want one-hot (16 wires) or a 4-bit binary
select? Is the ADC used in READ (then `sel_COL_MUX` must also select the read
column during READ)?

### O7. `pulse_width` range

`pulse_width[7:0]` gives 1..255 clk cycles, i.e. up to 25.5 µs at the planned
10 MHz clock (100 ns per step).

**Question:** what are the PROG and ERASE pulse widths of the Y-Flash cell?
If any is longer than 25.5 µs, or needs a finer step than 100 ns, the bus
must be wider (e.g. 16 bits = up to 6.5 ms) or the clock faster.

### O4. PROG target weight

The PROG payload (target weight) is no longer sent to the core, because the
`pulse_num` field sets the level. Confirm that the core needs no target value.
