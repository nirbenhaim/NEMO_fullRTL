"""Run the timing scenario, check every mode's timing on the trace, and cut
the waveform windows used by the document "NEMO wrapper and controller:
modes and timing".

Usage (from NEMO_RTL/):
    python tb/timing_doc/run_timing_scenario.py          # simulate + check + windows
    python tb/timing_doc/run_timing_scenario.py --no-sim # reuse out/trace.csv

Outputs (tb/timing_doc/out/):
    trace.csv            one line per clk cycle (written by the testbench)
    scenario.wlf         Questa waveform database of the same run
    timing_checks.txt    every timing check with PASS / FAIL
    wave_<win>.do        Questa wave setup for each window:
                           vsim -view tb/timing_doc/out/scenario.wlf -do tb/timing_doc/out/wave_prog.do
    wave_<win>.json      the window's signal segments (used to draw the doc waveforms)
"""
import argparse
import csv
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]          # NEMO_RTL/
OUT = ROOT / "tb" / "timing_doc" / "out"
TB = "nemo_timing_scenario_tb"
CLK_NS = 10                                          # simulation clk period

TPROG, TERASE = 5, 2                                 # pulse_width values sent by the testbench
GAP = 1                                              # controller_pkg::PULSE_GAP
TINF, NCOL, NPLANE, T_TAIL = 1, 16, 8, 4
T_COL = NPLANE * TINF                                # 8: columns back to back, no boundary
T_INF_MODE = NCOL * T_COL + 1                        # 129: 128 conversions + tree sample of the last b0
N_SWEEP = NCOL * T_COL                               # 128


def simulate():
    OUT.mkdir(parents=True, exist_ok=True)
    cmds = [
        ["vlog", "-sv", "-work", "work", "-f", "tb/timing_doc/nemo_timing_scenario_tb.f"],
        ["vsim", "-c", f"work.{TB}", "-voptargs=+acc", "-wlf", str(OUT / "scenario.wlf"),
         "-l", str(OUT / "scenario_log.txt"), "-do", "log -r /*; run -all; quit -f"],
    ]
    for c in cmds:
        print("Running:", " ".join(c))
        if subprocess.run(c, cwd=ROOT).returncode != 0:
            sys.exit("simulation failed")


# ----------------------------------------------------------------------------
# Checks
# ----------------------------------------------------------------------------
class Checker:
    def __init__(self):
        self.lines, self.n_pass, self.n_fail = [], 0, 0

    def __call__(self, group, cond, msg):
        ok = bool(cond)
        self.n_pass += ok
        self.n_fail += not ok
        self.lines.append(f"{'PASS' if ok else 'FAIL'}  [{group}] {msg}")


def check_all(R):
    ck = Checker()
    cyc = sorted(R)
    I = lambda c, k: int(R[c][k])
    S = lambda c, k: R[c][k]

    accepts = [c for c in cyc if S(c, "ctrl_valid") == "1" and S(c, "state") == "S_IDLE"]
    res = {}

    # --- command entry (every accepted command) ---
    for a in accepts:
        ck("entry", S(a - 1, "frame_done_clk") == "1" and S(a, "host_valid") == "1",
           f"cyc {a}: frame_done_clk at {a-1}, host_valid + ctrl_valid at {a} (1 cycle after the sync edge)")
        ck("entry", S(a + 1, "state") != "S_IDLE" and S(a + 1, "busy") == "1",
           f"cyc {a}: controller leaves S_IDLE and raises busy at {a+1} (1 cycle after accept)")
        last_sclk = max(c for c in range(a - 20, a) if S(c, "sclk") == "1" and S(c - 1, "sclk") == "0")
        res.setdefault("entry_lat", []).append(a - last_sclk)

    def pe_mode(phase, code, T, N, state):
        a = next(c for c in accepts if S(c, "phase") == phase)
        wl, bl = I(a + 1, "wl_idx"), I(a + 1, "bl_idx")
        ck(phase, (wl, bl) == (37, 71) and I(a + 1, "wl_cnt") == 1 and I(a + 1, "bl_cnt") == 1,
           f"selectors one-hot at the cell from {a+1}: sel_WL[{wl}] (SA 2 * 16 + ROW 5), sel_BL[{bl}] (PE 1 * 64 + COL 7)")
        ck(phase, S(a + 1, "pe_state") == "PE_HIZ" and S(a + 2, "pe_state") == "PE_SELECT"
           and I(a + 1, "pulses") == 0, "PE_HIZ at accept+1 (mode HIZ), PE_SELECT at accept+2")
        ck(phase, I(a, "pulse_width") == T and I(a, "pulse_num") == N,
           f"frame fields at accept {a}: pulse_num = {N}, pulse_width = {T} (latched with the command)")
        od = next(c for c in range(a + 2, a + 50) if S(c, "op_done") == "1")
        p0 = od + 1
        ck(phase, I(p0, "pulses") == code and I(od, "pulses") == 0,
           f"first pulse starts at {p0}, the cycle after op_done in PE_SELECT ({od})")
        # pulse train
        train = []
        c = p0
        while S(c, "pe_state") == "PE_PULSE":
            train.append(I(c, "pulses"))
            c += 1
        exp = ([code] * T + [0] * GAP) * (N - 1) + [code] * T
        ck(phase, train == exp, f"{N} pulses of {T} cycles with {GAP} HIZ gap: train = {len(train)} cycles")
        edges = sum(1 for x in range(p0, c) if S(x, "aclk_h2") == "1")
        ck(phase, edges == N * T, f"analog_data_clk: {edges} rising edges = {N} x {T} mode cycles")
        ck(phase, all(I(x, "wl_idx") == 37 and I(x, "bl_idx") == 71 for x in range(a + 1, c)),
           "selectors constant from set-up to the end of the train")
        ack = c
        od2 = next(x for x in range(ack, ack + 50) if S(x, "op_done") == "1")
        ck(phase, S(ack, "pe_state") == "PE_WAIT_ACK" and S(od2 + 1, "pe_state") == "PE_COMPLETE"
           and S(od2 + 2, "state") == "S_IDLE",
           f"PE_WAIT_ACK at {ack}, op_done {od2}, PE_COMPLETE {od2+1}, S_IDLE {od2+2}")
        ck(phase, I(od2 + 2, "wl_cnt") == 1 and I(od2 + 3, "wl_cnt") == 0 and I(od2 + 3, "bl_cnt") == 0,
           f"selectors released at {od2+3}, one cycle after S_IDLE (mode already HIZ)")
        ck(phase, S(od2 + 2, "busy") == "0", "busy low with S_IDLE")
        res[phase] = dict(accept=a, op_done1=od, first_pulse=p0, ack=ack, op_done2=od2,
                          idle=od2 + 2, release=od2 + 3, busy_cycles=od2 + 2 - (a + 1))

    pe_mode("prog", 2, TPROG, 3, "S_PROGRAM")
    pe_mode("erase", 3, TERASE, 2, "S_ERASE")

    # --- READ ---
    a = next(c for c in accepts if S(c, "phase") == "read")
    ck("read", I(a + 1, "pulses") == 0 and I(a + 1, "wl_idx") == 37 and I(a + 2, "pulses") == 1,
       f"set-up cycle {a+1} (selectors on, mode HIZ), mode READ from {a+2}")
    od = next(c for c in range(a + 2, a + 50) if S(c, "op_done") == "1")
    ck("read", all(I(c, "pulses") == 1 for c in range(a + 2, od + 1)) and I(od + 1, "pulses") == 0,
       f"mode READ held until op_done ({od}), HIZ from {od+1}")
    ck("read", S(od, "read_done") == "1" and S(od + 1, "read_data") == "1" and S(od + 1, "read_match") == "1",
       f"read_done at op_done ({od}); read_data = 1 and read_match = 1 from {od+1}")
    ck("read", S(od + 1, "state") == "S_IDLE" and I(od + 2, "wl_cnt") == 0,
       f"S_IDLE at {od+1}, selectors released at {od+2}")
    edges = sum(1 for c in range(a + 2, od + 1) if S(c, "aclk_h2") == "1")
    ck("read", edges == od - a - 1, f"analog_data_clk: {edges} edges = READ cycles")
    res["read"] = dict(accept=a, read_on=a + 2, op_done=od, idle=od + 1)

    # --- INF collection ---
    beats = [c for c in cyc if S(c, "phase") == "inf" and S(c, "ctrl_valid") == "1"]
    ck("inf", len(beats) == 257, f"{len(beats)} controller beats: 1 start + 256 pixels")
    pix = beats[1:]
    ck("inf", all(S(b, "buf_rw") == "1" and I(b, "buf_add") == k for k, b in enumerate(pix)),
       "pixel k written to input-buffer entry k on its beat (buf_read_write = 1, buf_reg_add = k)")
    L = pix[-1]
    ck("inf", S(L, "inf_start") == "1", f"inf_start with the last pixel ({L})")
    pre = L + 1
    ck("inf", S(pre, "state") == "S_COMPUTE" and S(pre, "inf_pre") == "1" and I(pre, "pulses") == 0
       and I(pre, "bl_colpos") == 0 and S(pre, "sel_col_mux") == "0001" and I(pre, "bit_sel") == 7,
       f"preload {pre}: mode HIZ, columns 0 on sel_BL, sel_COL_MUX = 0001, bit_sel = 7")
    s0 = pre + 1
    inf_cycles = [c for c in cyc if I(c, "pulses") == 4]
    ck("inf", inf_cycles[0] == s0 and len(inf_cycles) == T_INF_MODE and inf_cycles[-1] == s0 + T_INF_MODE - 1,
       f"mode INF from {s0} for {len(inf_cycles)} cycles (16 x {T_COL} + 1), no gap")
    # n = cycle from the first INF cycle; column k = n // 8 holds sel_BL for n = 8k .. 8k+7
    errs = dict(plane=0, col=0, adc=0, start=0, tree=0, dsa=0, act=0, actv=0, aclk=0)
    for n in range(N_SWEEP + T_TAIL):
        c = s0 + n
        if n <= N_SWEEP:                                   # mode INF (sweep + last tree sample)
            plane = 7 - n % T_COL if n < N_SWEEP else 7
            colpos = min(n // T_COL, NCOL - 1)
            errs["plane"] += I(c, "wl_plane") != plane
            errs["col"] += I(c, "bl_colpos") != colpos
            errs["adc"] += S(c, "sel_col_mux") != f"{1 << colpos:04x}"
            errs["aclk"] += S(c, "aclk_h2") != "1"
        errs["start"] += (S(c, "start") == "1") != (1 <= n <= N_SWEEP)
        errs["tree"] += (S(c, "tree_rv") == "1") != (1 <= n <= N_SWEEP)
        errs["dsa"] += (S(c, "dsa_clear") == "1") != (n < N_SWEEP and n % T_COL == 1)
        errs["act"] += (S(c, "act_start") == "1") != (n >= T_COL + 1 and n % T_COL == 1)
        errs["actv"] += (S(c, "act_valid") == "1") != (n >= T_COL + 2 and n % T_COL == 2)
    ck("inf", errs["plane"] == 0, "sel_WL: plane 7-j in column cycle j = 0..7 (one cycle per plane, MSB first), columns back to back")
    ck("inf", errs["col"] == 0, "sel_BL: columns k, 16+k, 32+k, 48+k, held exactly 8 cycles; k+1 right after b0 of k")
    ck("inf", errs["adc"] == 0, "sel_COL_MUX: one-hot k, switches on the same edge as sel_BL")
    ck("inf", errs["start"] == 0, "start (tree sample) in every cycle 1..128: plane s sampled one cycle after its conversion, also across the column switch")
    ck("inf", errs["tree"] == 0, "tree_result_valid in cycles 1..128, from the falling edge of each start cycle (tree registers on the falling edge)")
    ck("inf", errs["dsa"] == 0, "dsa_clear in cycle 1 of every column, with its first tree result (DSA load)")
    ck("inf", errs["act"] == 0, "act_start in cycle 9 of column k (= cycle 1 of column k+1): the rising edge after the 8th tree result")
    ck("inf", errs["actv"] == 0, "act_valid in cycle 10 of column k (act_sat latency 1)")
    ck("inf", errs["aclk"] == 0, f"analog_data_clk: one rising edge in every INF cycle ({T_INF_MODE})")
    cdn = next(c for c in cyc if S(c, "compute_done") == "1")
    ck("inf", cdn == s0 + N_SWEEP + T_TAIL - 1 and S(cdn + 1, "state") == "S_RESULT" and S(cdn + 2, "state") == "S_IDLE",
       f"compute_done at {cdn} (last of the {T_TAIL} tail cycles), S_RESULT {cdn+1}, S_IDLE {cdn+2}")
    irq = next(c for c in cyc if S(c, "irq") == "1")
    ck("inf", irq <= cdn + 1 and I(irq, "cols_captured") == 16, f"irq at {irq}, after the 16th column is stored")
    ck("inf", I(s0 + N_SWEEP + 1, "bl_cnt") == 0 and S(s0 + N_SWEEP + 1, "sel_col_mux") == "0000"
       and I(s0 + N_SWEEP + 1, "pulses") == 0 and I(s0 + N_SWEEP + 2, "wl_cnt") == 0,
       f"after the last tree sample: mode HIZ, sel_BL and sel_COL_MUX 0 from {s0 + N_SWEEP + 1}, sel_WL 0 from {s0 + N_SWEEP + 2}")
    res["inf"] = dict(first_beat=beats[0], last_pixel=L, preload=pre, inf_on=s0, compute_done=cdn,
                      irq=irq, result=cdn + 1, idle=cdn + 2, beat_period=pix[1] - pix[0])

    # --- global ---
    ck("all", not any(R[c]["aclk_h1"] == "1" for c in cyc), "analog_data_clk is 0 in the first half of every cycle")
    ck("all", not any(R[c]["aclk_h2"] == "1" and R[c]["pulses"] == "0" for c in cyc),
       "analog_data_clk is 0 in every HIZ cycle")
    return ck, res


# ----------------------------------------------------------------------------
# Waveform windows
# ----------------------------------------------------------------------------
STATE_SHORT = {"S_IDLE": "IDLE", "S_PROGRAM": "PROGRAM", "S_ERASE": "ERASE", "S_READ": "READ",
               "S_COLLECT_DATA": "COLLECT", "S_COMPUTE": "COMPUTE", "S_RESULT": "RESULT"}
PE_SHORT = {"PE_HIZ": "HIZ", "PE_SELECT": "SELECT", "PE_PULSE": "PULSE", "PE_WAIT_ACK": "WAIT_ACK",
            "PE_COMPLETE": "DONE"}
MODE = {"0": "HIZ 000", "1": "READ 001", "2": "PROG 010", "3": "ERASE 011", "4": "INF 100"}
CMD = MODE


def v_sel(r):
    if int(r["wl_cnt"]) == 0 and int(r["bl_cnt"]) == 0:
        return "0"
    if int(r["wl_cnt"]) == 1 and int(r["bl_cnt"]) == 1:
        return f"WL{r['wl_idx']} BL{r['bl_idx']}"
    return "multi"


def v_wl(r):
    if int(r["wl_cnt"]) == 0:
        return "0"
    if int(r["wl_plane"]) >= 0:
        return f"b{r['wl_plane']}"
    i = int(r["wl_idx"])
    return f"bit {i} = SA {i // 16} * 16 + ROW {i % 16}" if int(r["wl_cnt"]) == 1 else "other"


def v_bl(r):
    if int(r["bl_cnt"]) == 0:
        return "0"
    k = int(r["bl_colpos"])
    if k >= 0:
        return f"k={k}: BL {k},{16 + k},{32 + k},{48 + k} of each PE (16 bits)"
    i = int(r["bl_idx"])
    return f"bit {i} = PE {i // 64} * 64 + COL {i % 64}" if int(r["bl_cnt"]) == 1 else "other"


def v_adc(r):
    if r["sel_col_mux"] == "0000":
        return "0"
    k = int(r['sel_col_mux'], 16).bit_length() - 1
    return f"k={k}: 0x{r['sel_col_mux'].upper()} (mux input {k})"


def v_hd(r):
    h = r["host_data"].upper()
    return f"0x{h[:4]}_{h[4:]}"


# name shown, kind (b = bit, v = bus, c = analog clock, k = clk), value function, Questa path
SIG = {
    "clk":        ("clk", "k", None, "clk"),
    "csn":        ("csn", "b", lambda r: r["csn"], "csn"),
    "sclk":       ("sclk", "b", lambda r: r["sclk"], "sclk"),
    "mosi":       ("mosi", "b", lambda r: r["mosi"], "mosi"),
    "pulse_num":  ("pulse_num", "v", lambda r: r["pulse_num"], "dut/host_pulse_num"),
    "pulse_width": ("pulse_width", "v", lambda r: r["pulse_width"], "dut/host_pulse_width"),
    "frame_done": ("frame_done_clk", "b", lambda r: r["frame_done_clk"], "dut/frame_done_clk"),
    "host_valid": ("host_valid", "b", lambda r: r["host_valid"], "dut/host_valid"),
    "host_cmd":   ("host_cmd", "v", lambda r: CMD[r["host_cmd"]], "dut/host_cmd"),
    "host_data":  ("host_data", "v", v_hd, "dut/host_data"),
    "pi_valid":   ("pi_valid_out", "b", lambda r: r["pi_valid"], "dut/pi_valid_out"),
    "ctrl_valid": ("ctrl valid", "b", lambda r: r["ctrl_valid"], "dut/ctrl_valid"),
    "op_done":    ("op_done", "b", lambda r: r["op_done"], "op_done"),
    "wrd":        ("weight_read_data", "v", lambda r: r["weight_read_data"], "weight_read_data"),
    "state":      ("state", "v", lambda r: STATE_SHORT[r["state"]], "dut/u_ann_controller/state"),
    "pe_state":   ("pe_state", "v", lambda r: PE_SHORT[r["pe_state"]], "dut/u_ann_controller/pe_state"),
    "pe_left":    ("pe_left", "v", lambda r: r["pe_left"] if r["pe_state"] == "PE_PULSE" else "-",
                   "dut/u_ann_controller/pe_left"),
    "rd_go":      ("rd_go", "b", lambda r: r["rd_go"], "dut/u_ann_controller/rd_go"),
    "pixel_cnt":  ("pixel_cnt", "v", lambda r: r["pixel_cnt"], "dut/u_ann_controller/pixel_cnt"),
    "buf_rw":     ("buf_read_write", "b", lambda r: r["buf_rw"], "dut/buf_read_write"),
    "buf_add":    ("buf_reg_add", "v", lambda r: r["buf_add"], "dut/buf_reg_add"),
    "inf_start":  ("inf_start", "b", lambda r: r["inf_start"], "dut/ctrl_inf_start"),
    "inf_pre":    ("inf_pre", "b", lambda r: r["inf_pre"], "dut/u_ann_controller/inf_pre"),
    "step":       ("step_cnt", "v", lambda r: "-" if r["inf_tail"] == "1" or r["state"] != "S_COMPUTE" or r["inf_pre"] == "1" else r["step_cnt"],
                   "dut/u_ann_controller/step_cnt"),
    "colcnt":     ("col_cnt", "v", lambda r: r["col_cnt"] if r["state"] == "S_COMPUTE" and r["inf_pre"] != "1" and r["inf_tail"] != "1" else "-",
                   "dut/u_ann_controller/col_cnt"),
    "tail":       ("tail cycle", "v", lambda r: r["inf_cyc"] if r["inf_tail"] == "1" else "-",
                   "dut/u_ann_controller/inf_cyc"),
    "bit_sel":    ("buf_bit_sel", "v", lambda r: r["bit_sel"] if r["state"] == "S_COMPUTE" else "-", "dut/buf_bit_sel"),
    "sel":        ("sel_WL / sel_BL", "v", v_sel, "sel_WL"),
    "sel_wl":     ("sel_WL", "v", v_wl, "sel_WL"),
    "sel_bl":     ("sel_BL", "v", v_bl, "sel_BL"),
    "sel_col_mux":    ("sel_COL_MUX", "v", v_adc, "sel_COL_MUX"),
    "pulses":     ("pulses", "v", lambda r: MODE[r["pulses"]], "pulses"),
    "aclk":       ("analog_data_clk", "c", lambda r: r["aclk_h2"], "analog_data_clk"),
    "start":      ("start", "b", lambda r: r["start"], "start"),
    "tree_rv":    ("tree_result_valid", "b", lambda r: r["tree_rv"], "tree_result_valid"),
    "dsa_clear":  ("dsa_clear", "b", lambda r: r["dsa_clear"], "dsa_clear"),
    "act_start":  ("act_start", "b", lambda r: r["act_start"], "act_start"),
    "act_valid":  ("act_valid", "b", lambda r: r["act_valid"], "act_valid"),
    "cols":       ("columns stored", "v", lambda r: r["cols_captured"], "dut/cols_captured"),
    "compute_done": ("compute_done", "b", lambda r: r["compute_done"], "dut/u_ann_controller/compute_done"),
    "read_done":  ("read_done", "b", lambda r: r["read_done"], "dut/ctrl_read_done"),
    "read_data":  ("read_data", "v", lambda r: r["read_data"], "dut/ctrl_read_data"),
    "read_match": ("read_match", "b", lambda r: r["read_match"], "dut/ctrl_read_match"),
    "busy":       ("busy", "b", lambda r: r["busy"], "dut/ctrl_busy"),
    "irq":        ("irq", "b", lambda r: r["irq"], "irq"),
}

# group of each signal in the drawing: P = wrapper pad, W = wrapper internal,
# C = controller internal, O = controller output (to the analog core / datapath)
GROUP = {"clk": "P", "csn": "P", "sclk": "P", "mosi": "P", "pulse_num": "W", "pulse_width": "W", "op_done": "P", "wrd": "P",
         "frame_done": "W", "host_valid": "W", "host_cmd": "W", "host_data": "W", "pi_valid": "W", "ctrl_valid": "W",
         "state": "C", "pe_state": "C", "pe_left": "C", "rd_go": "C", "pixel_cnt": "C", "inf_pre": "C",
         "step": "C", "colcnt": "C", "tail": "C", "bit_sel": "C", "buf_rw": "C", "buf_add": "C",
         "sel": "O", "sel_wl": "O", "sel_bl": "O", "sel_col_mux": "O", "pulses": "O", "aclk": "O",
         "start": "O", "dsa_clear": "O", "act_start": "O", "inf_start": "W", "compute_done": "C",
         "read_done": "C", "read_data": "C", "read_match": "C", "busy": "C",
         "tree_rv": "P", "act_valid": "P", "cols": "W", "irq": "P"}


def windows(res):
    p, e, rd, inf = res["prog"], res["erase"], res["read"], res["inf"]
    return {
        "entry": (p["accept"] - 40, p["accept"] + 4,
                  ["clk", "csn", "sclk", "mosi", "frame_done", "host_valid", "host_cmd", "host_data", "pi_valid",
                   "ctrl_valid", "state", "busy"]),
        "prog": (p["accept"] - 3, p["release"] + 3,
                 ["clk", "host_cmd", "host_data", "ctrl_valid", "pulse_num", "pulse_width", "op_done", "state",
                  "pe_state", "pe_left", "busy", "sel_wl", "sel_bl", "pulses", "aclk"]),
        "erase": (e["accept"] - 3, e["release"] + 3,
                  ["clk", "host_cmd", "host_data", "ctrl_valid", "pulse_num", "pulse_width", "op_done", "state",
                   "pe_state", "pe_left", "busy", "sel_wl", "sel_bl", "pulses", "aclk"]),
        "read": (rd["accept"] - 3, rd["idle"] + 4,
                 ["clk", "host_cmd", "host_data", "ctrl_valid", "op_done", "wrd", "state", "rd_go", "read_done",
                  "read_data", "read_match", "busy", "sel_wl", "sel_bl", "pulses", "aclk"]),
        "inf_start": (inf["last_pixel"] - 2, inf["inf_on"] + 19,
                      ["clk", "host_data", "ctrl_valid", "pixel_cnt", "buf_rw", "inf_start", "state", "inf_pre", "colcnt",
                       "step", "bit_sel", "sel_wl", "sel_bl", "sel_col_mux", "pulses", "aclk", "start",
                       "tree_rv", "dsa_clear", "act_start", "act_valid"]),
        "inf_end": (inf["compute_done"] - 13, inf["idle"] + 2,
                    ["clk", "state", "colcnt", "step", "tail", "sel_wl", "sel_bl", "sel_col_mux", "pulses", "aclk", "start",
                     "tree_rv", "act_start", "act_valid", "cols", "compute_done", "irq", "busy"]),
    }


def segments(R, a, b, keys):
    rows = []
    for i, k in enumerate(keys):
        name, kind, fn, _ = SIG[k]
        if kind == "k":
            continue
        cur, start = None, a
        for c in range(a, b + 1):
            v = fn(R[c])
            if v != cur:
                if cur is not None:
                    rows.append(dict(i=i, a=start, b=c - 1, v=cur))
                cur, start = v, c
        rows.append(dict(i=i, a=start, b=b, v=cur))
    return rows


def questa_do(name, a, b, keys):
    t0, t1 = a * CLK_NS - CLK_NS // 2, b * CLK_NS + CLK_NS // 2
    lines = [f"# Questa wave window '{name}' (cycles {a}..{b})",
             f"#   vsim -view tb/timing_doc/out/scenario.wlf -do tb/timing_doc/out/wave_{name}.do",
             "onerror {resume}", "delete wave *"]
    seen = set()
    for k in keys:
        _, kind, _, path = SIG[k]
        paths = ["sel_WL", "sel_BL"] if k == "sel" else [path]
        for pth in paths:
            if pth in seen:
                continue
            seen.add(pth)
            radix = "-radix hexadecimal " if pth in ("sel_WL", "sel_BL", "sel_COL_MUX") else ""
            lines.append(f"add wave -noupdate {radix}scenario:/{TB}/{pth}")
    lines += ["configure wave -signalnamewidth 1", f"wave zoom range {t0}ns {t1}ns", "update"]
    return "\n".join(lines) + "\n"


# ----------------------------------------------------------------------------
# 35-bit SPI frame of the PROG command, and tables for the document
# ----------------------------------------------------------------------------
FIELDS = [  # name, frame msb, frame lsb (frame bit = host_data bit + 3)
    ("pulse_num", 34, 27), ("PE", 26, 25), ("SA", 24, 21), ("ROW", 20, 17),
    ("COL", 16, 11), ("pulse_width", 10, 3), ("cmd", 2, 0)]


def spi_frame(R, res, ck):
    a = res["prog"]["accept"]
    fall = max(c for c in R if c < a and R[c]["csn"] == "0" and R[c - 1]["csn"] == "1")
    rises = [c for c in range(fall, a) if R[c]["sclk"] == "1" and R[c - 1]["sclk"] == "0"]
    bits = [int(R[c]["mosi"]) for c in rises]
    word = int(R[a]["host_data"], 16)
    cmd = int(R[a]["host_cmd"])
    exp = [((word << 3 | cmd) >> b) & 1 for b in range(34, -1, -1)]
    ck("entry", len(bits) == 35 and bits == exp,
       f"PROG SPI frame: {len(bits)} bits on mosi at the sclk rises = {{host_data 0x{word:08X}, cmd {cmd:03b}}}")
    val = {}
    for nm, msb, lsb in FIELDS:
        v = 0
        for b in range(msb, lsb - 1, -1):
            v = v << 1 | bits[34 - b]
        val[nm] = dict(msb=msb, lsb=lsb, v=v, bin=format(v, f"0{msb - lsb + 1}b"))
    return dict(bits=bits, host_data=f"{word:08X}", cmd=cmd, fields=val, csn_fall=fall, first_rise=rises[0],
                last_rise=rises[-1], accept=a, frame=f"{(word << 3 | cmd):09X}")


def hex_groups(h):
    """256-bit hex (64 digits) -> 16 groups of 4 digits, MSB group first."""
    return " ".join(h[i:i + 4].upper() for i in range(0, 64, 4))


def doc_tables(R, res):
    inf, p = res["inf"], res["prog"]
    out = []
    # PROG selectors
    r = R[p["accept"] + 1]
    out.append("## PROG selectors (cycle accept+1)\n")
    out.append(f"sel_WL = {hex_groups(r['sel_wl_hex'])}\nsel_BL = {hex_groups(r['sel_bl_hex'])}\n"
               f"wl_idx = {r['wl_idx']}, bl_idx = {r['bl_idx']}\n")
    # sel_WL per plane (column 0)
    out.append("## sel_WL per plane, column 0\n")
    s0 = inf["inf_on"]
    for j in range(8):
        r = R[s0 + j]
        out.append(f"b{r['wl_plane']}  {hex_groups(r['sel_wl_hex'])}")
    out.append("\n## sel_BL / sel_COL_MUX per column position\n")
    for k in (0, 1, 2, 15):
        c = s0 + k * T_COL + 2
        r = R[c]
        out.append(f"k={r['bl_colpos']:>2}  sel_COL_MUX = {r['sel_col_mux'].upper()}  sel_BL = {hex_groups(r['sel_bl_hex'])}")
    # compute table: preload + column 0 (j = 0..7) + the first cycles of column 1
    out.append("\n## column table (cycle from last pixel)\n")
    hdr = ["j", "cycle", "buf_bit_sel", "sel_WL", "ADC converts", "start", "tree_result_valid", "sel_BL",
           "sel_COL_MUX", "pulses", "dsa_clear", "act_start", "act_valid"]
    out.append("| " + " | ".join(hdr) + " |")
    L = inf["last_pixel"]
    for c in range(inf["preload"], s0 + T_COL + 3):
        r = R[c]
        j = "pre" if c == inf["preload"] else str(c - s0)
        pl = int(r["wl_plane"])
        wl = "0" if int(r["wl_cnt"]) == 0 else f"b{pl}"
        conv = wl if (s0 <= c < s0 + N_SWEEP) else "-"
        k = int(r["bl_colpos"])
        out.append("| " + " | ".join([j, str(c - L), r["bit_sel"], wl, conv, r["start"], r["tree_rv"],
                                       f"k={k}" if k >= 0 else "0", r["sel_col_mux"].upper(), MODE[r["pulses"]],
                                       r["dsa_clear"], r["act_start"], r["act_valid"]]) + " |")
    out.append("\n## compact compute table (cycle from last pixel)\n")
    out.extend(compact_compute_table(R, inf))
    return "\n".join(out) + "\n"


def compact_compute_table(R, inf):
    """Cycle, bit-plane on sel_WL, sel_BL columns, sel_COL_MUX: every bit of columns 0 and 1,
    then column 2, columns 3-14 summarised, column 15 to the end. Values read from the trace."""
    L, s0 = inf["last_pixel"], inf["inf_on"]
    rows = ["| Cycle (from last pixel) | Bit on sel_WL | sel_BL: columns on in each PE | sel_COL_MUX | What happens |",
            "|---|---|---|---|---|"]

    def cols(r):
        k = int(r["bl_colpos"])
        return ("none" if k < 0 else f"k={k}: {k}, {16+k}, {32+k}, {48+k}"), k

    def bit(r):
        return "-" if int(r["wl_cnt"]) == 0 else f"b{r['wl_plane']}"

    def cyc(a, b):
        return str(a - L) if a == b else f"{a - L}-{b - L}"

    def add(a, b, wl, note):
        r = R[a]
        rows.append(f"| {cyc(a, b)} | {wl} | {cols(r)[0]} | {r['sel_col_mux'].upper()} | {note} |")

    pre = inf["preload"]
    add(pre, pre, bit(R[pre]), "Preload: column 0 selected, mux input 0, mode still HIZ, no plane on the rows yet")
    T = T_COL
    for k in range(16):
        c0 = s0 + k * T
        if 3 <= k <= 14:
            if k == 3:
                rows.append(f"| {c0 - L}-{s0 + 15 * T - 1 - L} | b7 ... b0 | k=3 ... 14 | 0008 ... 4000 | "
                            "Same 8-cycle pattern for columns 3 to 14, back to back; sel_COL_MUX moves one bit per column |")
            continue
        cl = cols(R[c0])[1]
        adcs = f"ADC g of each PE converts column 16g+{cl} ({cl}, {16+cl}, {32+cl}, {48+cl})"
        if k <= 1:
            for j in range(8):
                r = R[c0 + j]
                n = f"Bit b{r['wl_plane']} of all 256 pixels on the rows. {adcs}" if j == 0 else f"Bit b{r['wl_plane']}"
                if j == 0 and k > 0:
                    n += f". The tree adds b0 of column {k - 1} in parallel"
                if r["dsa_clear"] == "1":
                    n += f". DSA loads the first tree result of column {k}"
                if r["act_start"] == "1":
                    n += f". act_start: activation of column {k - 1}"
                if r["act_valid"] == "1":
                    n += f". act_valid: column {k - 1} stored"
                add(c0 + j, c0 + j, bit(r), n)
        else:
            add(c0, c0 + 7, "b7 to b0", f"8 bits, one per cycle. {adcs}. Column {k - 1} finishes in parallel")
    # tail after the last column: one row per cycle, described from the trace
    for c in range(s0 + NCOL * T, inf["idle"] + 1):
        r = R[c]
        parts = [f"Mode {MODE[r['pulses']].split()[0]}"]
        if r["start"] == "1":
            parts.append("tree adds b0 of column 15")
        if r["act_start"] == "1":
            parts.append("act_start: activation of column 15")
        if r["act_valid"] == "1":
            parts.append("act_valid: column 15 stored")
        if r["irq"] == "1" and R[c - 1]["irq"] != "1":
            parts.append("irq: all 16 columns stored")
        if r["compute_done"] == "1":
            parts.append("compute_done")
        if r["state"] != "S_COMPUTE":
            parts.append(STATE_SHORT[r["state"]])
        add(c, c, bit(r), ", ".join(parts))
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-sim", action="store_true")
    args = ap.parse_args()
    if not args.no_sim:
        simulate()
    R = {int(r["cyc"]): r for r in csv.DictReader(open(OUT / "trace.csv"))}
    ck, res = check_all(R)
    text = "\n".join(ck.lines) + f"\n\nSUMMARY: {ck.n_pass} passed, {ck.n_fail} failed\n"
    text += "\nEVENTS: " + json.dumps(res, indent=1) + "\n"
    (OUT / "timing_checks.txt").write_text(text)
    print(text)
    spi = spi_frame(R, res, ck)
    (OUT / "wave_spi.json").write_text(json.dumps(spi))
    (OUT / "doc_tables.md").write_text(doc_tables(R, res))
    text = "\n".join(ck.lines) + f"\n\nSUMMARY: {ck.n_pass} passed, {ck.n_fail} failed\n"
    text += "\nEVENTS: " + json.dumps(res, indent=1) + "\n"
    (OUT / "timing_checks.txt").write_text(text)
    for name, (a, b, keys) in windows(res).items():
        (OUT / f"wave_{name}.do").write_text(questa_do(name, a, b, keys))
        info = dict(name=name, c0=a, c1=b,
                    signals=[dict(key=k, label=SIG[k][0], kind=SIG[k][1], group=GROUP[k]) for k in keys],
                    rows=segments(R, a, b, keys))
        (OUT / f"wave_{name}.json").write_text(json.dumps(info))
    return 0 if ck.n_fail == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
