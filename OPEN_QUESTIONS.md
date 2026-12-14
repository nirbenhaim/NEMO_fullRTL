# NEMO RTL – Open Questions (controller ↔ analog core)

Status as of 2026-12-12 (RTL Rev 8).

---

## Resolved by "Documentation of changes for NEMO at the ANN controller level and the wrapper"

| Earlier question | Decision (Rev 8) |
|---|---|
| Q1. Cell mode s0 / s1 / s2 | `pulses[2:0]` from the controller drives s2 s1 s0 of every WL / BL mux (`pulses[0]` = s0). It combines the host command with the pulse timing: PROG / ERASE = `pulse_num` pulses of `TPROG` / `TERASE` cycles; READ = constant until `op_done`; INF = constant for the whole sweep; HIZ otherwise. `host_cmd` (SPI frame bits [2:0]) goes only to the controller and is no longer a top-level output. |
| Q2. SIPO or parallel interface | Parallel. The core is driven by `sel_WL[255:0]` (bit = SA·16 + ROW) and `sel_BL[255:0]` (bit = PE·64 + COL). `ann_core_word`, `ann_input_bits` and `col_sel` are removed. |
| Q3. Feb TO placeholders | Deleted: `pulse`, `set`, `rst_dsa`, `row_sel` (`s0_p/s1_p/s2_p`), `clk_sipo`, `cs`. |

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

### O2. ADC holds its code into the next window

INF bit-steps are pipelined (8 cycles each). The adder tree samples the ADC
codes in the first cycle of the next window, while the next bit-plane is
already on `sel_WL`.

**Question:** does each SAR ADC hold its output code for at least one clock
after its 8-cycle conversion window ends? If not, `tree_start` must move one
cycle earlier (last cycle of the window).

### O3. Selector set-up time

- PROG / ERASE / READ: the selectors are set at least one cycle before the
  mode leaves HIZ, and released one cycle after it returns to HIZ.
- INF: `sel_BL` (column 0) is set one cycle before INF. `sel_WL` (plane b7)
  changes at the same edge as INF starts. Each later plane changes at a
  window boundary, with the mode still INF.

**Question:** is one clock (100 ns at 10 MHz) enough for the WL / BL muxes to
settle? Does the first plane need to be on the rows before the mode switches
to INF?

### O4. PROG target weight

The PROG payload (target weight) is no longer sent to the core, because the
`pulse_num` pad sets the level. Confirm that the core needs no target value.

### O5. Analog clock `analog_data_clk`

The controller now outputs `analog_data_clk` for the analog section. As built:

- It runs only while the mode (`pulses`) is not HIZ, so it starts with the
  first cycle of valid mode and selectors and stops when the mode returns to
  HIZ. It is low otherwise.
- It is the inverted core clock: each rising edge comes half a cycle after the
  mode and selectors change, in the middle of the data. There is one rising
  edge per mode cycle: `TPROG` / `TERASE` per PROG / ERASE pulse, one per READ
  cycle until `op_done`, and 8 per INF bit-plane.

**Question:** is this the clock the analog side expects? In particular:
should it also run in the HIZ gaps between PROG / ERASE pulses or while the
selectors are set up, and should the analog sample on its rising edge (middle
of the data) or on the same edge as the core clock?
