# NEMO RTL – Open Questions (controller ↔ analog core)

Status as of 2026-12-07. Each question needs an answer from the analog side
(Dima) before the RTL is changed.

---

## Q1. Cell "mode" signals s0 / s1 / s2

**Request:** three mode signals go to every cell. The proposal is to connect
`host_cmd[2:0]` to s0, s1, s2.

**What exists now:**

| Signal | Source | Behavior |
|---|---|---|
| `pulses[2:0]` (to the core) | controller | Same codes as `host_cmd` (HIZ 000, READ 001, PROG 010, ERASE 011, INF 100), but shows the code **only while a pulse is on**; HIZ otherwise |
| `host_cmd[2:0]` (top-level output) | last SPI frame | Command field of the last frame received, held until the **next frame** |
| `row_sel_internal` (internal, unused) | ROW field of `ann_core_word` | Leftover of the Feb TO pads `s0_p/s1_p/s2_p`. Dima's pad sheet calls these *row mux select*, not mode |

**Risk with raw `host_cmd`:** it changes on every SPI frame, including frames
the controller ignores while busy.

- During an inference the host sends HIZ frames to poll `busy` or read the
  results. `host_cmd` becomes 000 while the array is still computing, so every
  cell would switch to HIZ mode in the middle of the inference.
- During a long PROG train (`pulse_num` up to 255), any new frame, even one the
  controller rejects, would switch the cell mode under the pulse.

**Questions:**

1. **Held mode or timing?** Does each cell need a mode that is held for the
   whole operation (it sets the cell's switches), with `pulses` giving the
   timing separately? Or are s0–s2 themselves the timed pulse?
2. **Raw `host_cmd` or a latched command?** If the mode is held, can it come
   from the controller's latched command, which is safe against later frames?
   The proposed `cell_mode[2:0]`, with s0 = bit 0 and s2 = bit 2:

   | Controller state | `cell_mode` |
   |---|---|
   | S_PROGRAM | 010 (PROG) |
   | S_ERASE | 011 (ERASE) |
   | S_READ | 001 (READ) |
   | S_COLLECT_DATA / S_COMPUTE / S_RESULT | 100 (INF) |
   | S_IDLE | 000 (HIZ) |

   It holds from command accept until the operation finishes. Or is raw
   `host_cmd` really what the analog side needs?
3. **Is `pulses[2:0]` still needed?** If the cells get the mode on s0–s2, does
   the core still need the 3-bit `pulses` bus, or is a single `pulse_en` bit
   enough?
4. **Same s0/s1/s2 as Feb TO?** Are these the Feb TO `s0_p/s1_p/s2_p` pads? If
   yes, their old meaning (row mux select) is gone and `row_sel_internal` can be
   removed.

---

## Q2. SIPO or parallel interface to the analog core?

In the Feb TO, data reached the array serially: a SIPO shift register
(`sipo_in`, `clk_sipo`, `cs`), then a `set` strobe to latch it. The current
RTL assumes the new core takes **parallel buses** directly:

| Bus | Width | Content |
|---|---|---|
| `ann_core_word` | 32 | PROG/ERASE/READ: {payload, PE, SA, ROW, COL, 0}; INF: 0 address |
| `ann_input_bits` | 256 | Registered bit-serial activations, lane i → row i in every PE |
| `col_sel` | 4 | Column-mux select, common to all SAs and PEs |
| `pulses` | 3 | Operation code while a pulse is on (see Q1) |

**Question:** does the new analog core take these parallel buses, or does it
still have a SIPO shift register with a `set` latch, as in Feb TO?

- **Parallel:** the RTL is already correct. The Feb TO placeholders (Q3) can
  be deleted. Check that 256 + 32 + 4 + 3 wires into the core is acceptable
  for routing.
- **SIPO:** the controller needs a real serializer and a `set` strobe.
  - What is shifted, and in what order (address, weight, the 256 input bits
    per plane)?
  - How long is the chain, and what is the SIPO clock rate? A 256-bit shift
    per bit-plane would add about 256 cycles to each of the 128 bit-steps of
    an inference.
  - When must `set` fire? For example, after the shift and before the
    INF / PROG pulse.

---

## Q3. Legacy Feb TO signals in `nemo_top_wrapper.sv`

**Background:** in the Feb tape-out these were physical pads, driven
externally (FPGA). Dima's pad-mapping sheet
(`design_files/NEMO_NewTapeout_Interface_Dima - for analog.xlsx`, section
"CONTROLLER — INTERNAL SIGNALS") lists them as removed from the pad ring
because the on-chip controller generates them. The wrapper has one placeholder
per old pad (section "Internal signals"). **None of them drives an output;**
they only feed the lint sink.

| Feb TO pad | Role (Dima's sheet) | Placeholder in the wrapper | Status |
|---|---|---|---|
| `pulse` | Program pulse input | `pulse_internal = (pulses == PROG)` | Already carried by the `pulses[2:0]` port |
| `set` | Set/latch strobe, "controller drives at correct timing" | `set_internal = op_done & (PROG/ERASE pulse on)` | Timing never defined; as written it is **always 0**, because the controller expects `op_done` in PE_SELECT / PE_WAIT_ACK, where `pulses` = HIZ |
| `rst_dsa` | DSA accumulator reset | `rst_dsa_internal = dsa_clear` | Already carried by the `dsa_clear` port |
| `s0_p/s1_p/s2_p` | Row mux select | `row_sel_internal` = ROW field | Full address is on `ann_core_word` (see Q1.4) |
| `clk_sipo`, `cs` | SIPO shift clock / chip-select | `clk_sipo_internal`, `sipo_cs_internal` | Feb TO shifted data in serially; now the controller drives parallel buses. Also an AND-gated clock (glitch risk, flagged in Roman's review) |

**Depends on Q2:**

- **Parallel buses:** delete the five placeholders (and `dft_s_sel` /
  `dft_b_sel` if those are also dead).
- **SIPO + `set` still exist:** these placeholders are not enough and will be
  replaced by the real serializer and `set` strobe defined in Q2.

**Note:** `op_done` (analog → controller) is not connected yet; it will be
connected later. The controller already uses it for PE_SELECT → PE_PULSE and
PE_WAIT_ACK → PE_COMPLETE.
