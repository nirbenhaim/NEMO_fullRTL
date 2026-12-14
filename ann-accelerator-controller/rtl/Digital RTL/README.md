# NEMO digital datapath RTL: one AT slice (Roman)

SystemVerilog for one "AT slice" of the PE: 16 SA macros -> 16-input adder tree -> shift-accumulator (DSA) -> saturation.
Lab source: `~/Backend180/NEMO_SipoPiso/syn/tsl018_syn_2223/sv_files_start_sat_ant_dsaclr/` (version of 2026-11-29).
Technology: Tower 0.18 um (tsl18), clock 100 ns (10 MHz), core 1.8 V.

Change of 2026-11-29: new input `dsa_clear` (per-column clear from the controller, see `nemo_top_wrapper.sv` Rev 5).
The rest of the RTL is unchanged from the version used for the current layout (`sv_files_start_sat_ant`, 2026-11-10).

## Hierarchy

```
sa_to_adder_tree_wrapper          (top of the slice)
|-- SA_macro            x16           black-box stub of Dima's analog SA (no behavior)
|-- addr_tree_Nir_flow  u_addr_tree   16 x 7-bit -> 11-bit sum, one output register, latency 1 cycle
|-- dsa                 u_dsa         acc <= (acc << 1) + sum on each out_valid, 19 bits
`-- act_sat             u_act_sat     act_out = |acc[18:8] ? 255 : acc[7:0], registered
```

## Files

| File | What it is |
|---|---|
| `sa_to_adder_tree_wrapper.sv` | Top of the slice. Instantiates 16 `SA_macro`, the tree, the DSA and `act_sat`. |
| `addr_tree_Nir_flow.sv` | Adder tree. Samples `SA_OUT0..15` when `start` = 1; `out_valid` 1 cycle later (1-cycle tree, 2026-12-08). |
| `dsa.sv` | Digital shift-accumulator. Accumulates on `tree_result_valid` (= tree `out_valid`). Synchronous active-low reset. |
| `act_sat.sv` | Saturation to 8 bits. `act_valid` is a 1-cycle pulse, 1 cycle after `act_start`. ReLU not included yet. |
| `SA_macro.sv` | Placeholder for the analog SA: ports only, no logic. |
| `antenna_sim_stub.sv` | **Simulation only.** Empty model of the antenna-diode cell `ANTENNA_18_SVT_WTN`. Do not synthesize it. |
| `tb_addr_tree_Nir_flow.sv` | Testbench: adder tree alone. |
| `tb_tree_dsa_act.sv` | Testbench: tree -> DSA -> act_sat, 8 bit-planes x 2 inferences (results 176 and 255), DSA cleared by `rst_n`. |
| `tb_tree_dsa_act_dsaclr.sv` | Testbench: same chain with the per-column `dsa_clear`: column 1 = 255 (saturated), `dsa_clear`, column 2 = 176. |
| `run_sim.sh` | VCS commands for the three testbenches and a wrapper elaboration check. |

## Slice interface (signals that talk to the controller)

| Signal | Dir | Meaning |
|---|---|---|
| `clk`, `reset` | in | 100 ns clock; `reset` is active high at the wrapper (internally `rst_n = ~reset`). |
| `start` | in | 1-cycle pulse per bit-plane: the tree samples the 16 SA outputs on that edge. |
| `out_valid`, `sum[10:0]` | out | Tree result for one bit-plane, 1 cycle after `start`. |
| `dsa_clear` | in | 1-cycle pulse at the start of every column position: clears the DSA accumulator on that clock edge. |
| `acc_out[18:0]` | out | DSA accumulator (final 1 cycle after the 8th `out_valid`). |
| `act_start` | in | 1-cycle pulse after the 8th plane is accumulated. |
| `act_out[7:0]`, `act_valid` | out | Saturated result, valid 1 cycle after `act_start`; `act_out` is held until the next `act_start` (also across `dsa_clear`). |

The DSA reset is `~(reset | dsa_clear)`. The adder tree and `act_sat` reset only on `reset`.
All ports are flat (scalars or 1-D vectors). 2-D array ports are avoided on purpose: they break the SDC / P&R flow.

### Timing with the controller (`nemo_top_wrapper.sv` Rev 5)

Per column position: `dsa_clear` at cycle 0; each bit-plane takes 16 cycles and the controller pulses `start` at cycle 10 of it,
so `out_valid` comes at cycle 14, before the next `start` (cycle 26). Planes are sent MSB first (b7 .. b0), as the DSA's
`acc << 1` requires. After the 8th `out_valid` (cycle 126) the wrapper pulses `act_start` (cycle 127) and `act_valid` follows
at cycle 128; the next column's `dsa_clear` is at cycle 136.

## Simulation

On the lab (VCS): `bash run_sim.sh`. Run it from this folder.
The DSA instantiates one Tower standard cell (`BUF_X2_18_SVT_WTN`), so the script points VCS at the Tower standard-cell
Verilog models with `-v`. Those models are part of the Tower PDK and are **not** included here.

## Notes

- Uses Tower standard cells by name: `ANTENNA_18_SVT_WTN` (antenna diodes, physical-only) and `BUF_X2_18_SVT_WTN` (in `dsa.sv`).
- **Do not commit Tower PDK files (.lib, .lef, .gds, Verilog models) to GitHub.** They are under the Tower NDA.
- One slice gives 1 result channel. Parameter `ADC_INDEX` (0-3) picks which ADC channel of the 16 SAs the slice taps,
  so one PE = 4 slices = 4 results, and a 4-PE core gives 16 results per column position.
- Resolved since 2026-11-18: bit-plane order (the controller now sends MSB first) and the DSA clear (now `dsa_clear`).
- Open: ReLU (only needed if weights can be negative) and the requantization shift (which 8 of the 19 accumulator bits).
