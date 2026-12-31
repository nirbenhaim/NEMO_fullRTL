"""Full-RTL scenario: simulate full_chip_tb (wrapper + controller + digital
datapath RTL + behavioral array model), check it against an independent Python
reference, and cut the waveform windows for the document
"NEMO full RTL: modes, datapath and simulation".

    python tb/timing_doc/run_full_chip.py            # simulate + check + figures
    python tb/timing_doc/run_full_chip.py --no-sim   # reuse out_full/

Outputs in tb/timing_doc/out_full/: checks.txt, doc_tables.md,
wave_<win>.json and widget_<win>.js (via make_wave_widgets.build).
"""
import argparse
import csv
import json
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
OUT = HERE / "out_full"
sys.path.insert(0, str(HERE))
import make_wave_widgets as mw  # noqa: E402

T_COL, NCOL, NPLANE = 8, 16, 8   # 8-cycle columns, back to back
PROBE_PE, PROBE_G = 1, 0


def simulate():
    OUT.mkdir(parents=True, exist_ok=True)
    for c in (["vlog", "-sv", "-work", "work", "-f", "tb/timing_doc/full_chip_tb.f"],
              ["vsim", "-c", "work.full_chip_tb", "-voptargs=+acc", "-l", str(OUT / "sim_log.txt"),
               "-do", "run -all; quit -f"]):
        print("Running:", " ".join(c))
        if subprocess.run(c, cwd=ROOT, stdout=subprocess.DEVNULL).returncode != 0:
            sys.exit("simulation failed")


# ----------------------------------------------------------------------------
# Independent reference (array model + tree + DSA + act_sat, written from the
# specification, not from the RTL)
# ----------------------------------------------------------------------------
class Ref:
    def __init__(self, n):
        self.w = [int(x, 16) for x in (OUT / f"inf{n}_weights.hex").read_text().split()]
        self.pix = [int(x, 16) for x in (OUT / f"inf{n}_pixels.hex").read_text().split()]
        res = [l.split() for l in (OUT / f"inf{n}_results.hex").read_text().splitlines()]
        self.buf = [int(a, 16) for a, _ in res]
        self.spi = [int(b, 16) for _, b in res]
        self.clipped = 0
        self.out = [0] * 256
        self.acc_steps = {}
        for pe in range(4):
            for col in range(64):
                g, k = divmod(col, 16)
                acc = 0
                for b in range(7, -1, -1):
                    acc = ((acc << 1) + self.tree(pe, g, k, b)) & ((1 << 19) - 1)
                    self.acc_steps[(pe, g, k, b)] = acc
                self.out[pe * 64 + col] = 255 if acc >= 256 else acc
        for pe in range(4):
            for sa in range(16):
                for col in range(64):
                    for b in range(8):
                        if self.adc_raw(pe, sa, col // 16, col % 16, b) > 127:
                            self.clipped += 1

    def cell(self, pe, sa, row, col):
        return self.w[(pe << 14) | (sa << 10) | (row << 6) | col]

    def adc_raw(self, pe, sa, g, k, b):
        c = 16 * g + k
        return sum(self.cell(pe, sa, r, c) for r in range(16) if (self.pix[sa * 16 + r] >> b) & 1)

    def adc(self, pe, sa, g, k, b):
        return min(self.adc_raw(pe, sa, g, k, b), 127)

    def tree(self, pe, g, k, b):
        return sum(self.adc(pe, sa, g, k, b) for sa in range(16))


class Checker:
    def __init__(self):
        self.lines, self.n_pass, self.n_fail = [], 0, 0

    def __call__(self, group, cond, msg):
        ok = bool(cond)
        self.n_pass += ok
        self.n_fail += not ok
        self.lines.append(f"{'PASS' if ok else 'FAIL'}  [{group}] {msg}")


def I(r, k):
    return int(r[k])


def check_all(R, ref):
    ck = Checker()
    cyc = sorted(R)
    ev = {}

    def first(cond, lo=None):
        return next(c for c in cyc if (lo is None or c >= lo) and cond(R[c]))

    # ---- PROG / ERASE / READ: the array model sees the controller's selectors and pulses
    for ph, n, w0, w1, step in (("prog", 3, 0, 3, +1), ("erase", 2, 3, 1, -1)):
        pc = [c for c in cyc if R[c]["phase"] == ph]
        acc_c = first(lambda r: r["phase"] == ph and r["ctrl_valid"] == "1")
        idle = first(lambda r: r["phase"] == ph and r["busy"] == "0", acc_c + 2)
        code = "2" if ph == "prog" else "3"
        starts = [c for c in pc if R[c]["pulses"] == code and R[c - 1]["pulses"] != code]
        ev[ph] = dict(accept=acc_c, idle=idle, pulse_starts=starts)
        ws = [I(R[c], "cell_w") for c in pc]
        ck(ph, len(starts) == n, f"{n} {ph.upper()} pulses seen by the array model at cycles "
                                 f"{', '.join(str(s - acc_c) for s in starts)} after accept")
        ck(ph, I(R[acc_c], "cell_w") == w0 and I(R[idle], "cell_w") == w1,
           f"cell PE 1, SA 2, ROW 5, COL 7: weight {w0} before, {w1} after")
        steps_ok = all(I(R[s + 1], "cell_w") == I(R[s], "cell_w") + step for s in starts)
        ck(ph, steps_ok and len(set(ws)) == n + 1,
           f"one step of {step:+d} per pulse, applied at the end of the pulse's first cycle")
        sel_ok = all(R[c]["wl_idx"] == "37" and R[c]["bl_idx"] == "71" and R[c]["wl_cnt"] == "1"
                     and R[c]["bl_cnt"] == "1" for c in pc if R[c]["pulses"] == code)
        ck(ph, sel_ok, "during every pulse the model selects word line 37 and bit line 71 only")
    rc = [c for c in cyc if R[c]["phase"] == "read"]
    acc_r = first(lambda r: r["phase"] == "read" and r["ctrl_valid"] == "1")
    rd = first(lambda r: r["phase"] == "read" and r["read_done"] == "1")
    idle_r = first(lambda r: r["phase"] == "read" and r["busy"] == "0", acc_r + 2)
    ev["read"] = dict(accept=acc_r, read_done=rd, idle=idle_r)
    in_read = [c for c in rc if R[c]["pulses"] == "1"]
    ck("read", all(R[c]["weight_read_data"] == "1" for c in in_read),
       f"weight_read_data = 1 from the model during all {len(in_read)} READ cycles")
    ck("read", R[rd + 1]["read_data"] == "1" and R[rd + 1]["read_match"] == "1",
       f"read_done with op_done at accept + {rd - acc_r}; one cycle later read_data = 1, read_match = 1 "
       f"(expected weight 1)")

    # ---- INF 1 and INF 2: real tree / DSA / act_sat against the reference
    for n, phase in ((1, "inf1"), (2, "inf2")):
        rf = ref[n]
        tag = f"inf{n}"
        ic = [c for c in cyc if R[c]["phase"] == phase]
        last_px = first(lambda r: r["phase"] == phase and r["inf_start"] == "1")
        inf_on = first(lambda r: r["phase"] == phase and r["pulses"] == "4")
        done = first(lambda r: r["phase"] == phase and r["compute_done"] == "1")
        starts = [c for c in ic if R[c]["start"] == "1"]
        acts = [c for c in ic if R[c]["act_start"] == "1"]
        clears = [c for c in ic if R[c]["dsa_clear"] == "1"]
        ev[tag] = dict(last_pixel=last_px, inf_on=inf_on, compute_done=done, starts=starts[:3], acts=acts[:3])
        ck(tag, len(starts) == 128 and len(acts) == 16 and len(clears) == 16,
           f"controller strobes: start x{len(starts)}, dsa_clear x{len(clears)}, act_start x{len(acts)}")
        # The trace is sampled just after the falling edge. A tree that captures
        # on the rising edge shows out_valid / sum one row after start (lat 1);
        # one that captures on the falling edge shows them in the same row (lat 0).
        lat = tree_latency(R, ic, phase)
        ev[tag]["tree_lat"] = lat
        tv_ok = lat is not None
        ck(tag, tv_ok, "tree out_valid = start delayed by " +
           ("1 cycle, on every traced INF cycle (tree captures on the rising edge)" if lat == 1 else
            "half a cycle, on every traced INF cycle (tree captures on the falling edge)" if lat == 0 else
            "1 or half a cycle: neither holds on every traced INF cycle"))
        lat = 1 if lat is None else lat
        av_ok = all(R[c + 1]["act_v"] == R[c]["act_start"] for c in ic if c + 1 in R and R[c + 1]["phase"] == phase)
        ck(tag, av_ok, "act_valid = act_start delayed by 1 cycle")
        adc_err = sum(1 for i, c in enumerate(starts) for sa, key in ((0, "adc_sa0"), (2, "adc_sa2"), (4, "adc_sa4"), (15, "adc_sa15"))
                      if I(R[c], key) != rf.adc(PROBE_PE, sa, PROBE_G, i // 8, 7 - i % 8))
        ck(tag, adc_err == 0, f"ADC codes of PE 1, ADC 0, SA 0 / 2 / 4 / 15 held in each start cycle = reference "
                              f"({len(starts) * 4} codes)")
        sum_err = sum(1 for i, c in enumerate(starts)
                      if I(R[c + lat], "tree_sum") != rf.tree(PROBE_PE, PROBE_G, i // 8, 7 - i % 8))
        ck(tag, sum_err == 0, f"tree 4 (PE 1, ADC 0) sum {'one cycle' if lat else 'half a cycle'} after each start = reference, all 128 planes")
        acc_err = sum(1 for i, c in enumerate(starts)
                      if I(R[c + lat + 1], "acc") != rf.acc_steps[(PROBE_PE, PROBE_G, i // 8, 7 - i % 8)])
        ck(tag, acc_err == 0, "tree 4 DSA accumulator after each plane = reference (acc = 2 * acc + sum, MSB first)")
        clr_ok = all(I(R[c + 1], "acc") == 0 for c in clears)
        ck(tag, clr_ok, "acc_out = 0 in the cycle after each dsa_clear")
        act_err = sum(1 for k, c in enumerate(acts) if I(R[c + 1], "act_out") != rf.out[PROBE_PE * 64 + PROBE_G * 16 + k])
        ck(tag, act_err == 0, "tree 4 act_out after each act_start = reference outputs 64 to 79 (saturate at 255)")
        ck(tag, R[done + 3]["cols_captured"] == "16" or any(R[c]["cols_captured"] == "16" for c in ic),
           "the wrapper stored all 16 column positions (columns stored = 16)")
        nbad = sum(1 for o in range(256) if rf.buf[o] != rf.out[o])
        ck(tag, nbad == 0, f"output buffer = reference for all 256 outputs ({nbad} differ)")
        ck(tag, rf.spi == rf.buf, "the 64 result words read over SPI (65 HIZ frames) = output buffer")
    return ck, ev


# ----------------------------------------------------------------------------
# Waveform windows
# ----------------------------------------------------------------------------
MODE = {"0": "HIZ 000", "1": "READ 001", "2": "PROG 010", "3": "ERASE 011", "4": "INF 100"}
PE_SHORT = {"PE_HIZ": "HIZ", "PE_SELECT": "SELECT", "PE_PULSE": "PULSE", "PE_WAIT_ACK": "WAIT_ACK",
            "PE_COMPLETE": "DONE"}


def v_wl(r):
    if r["wl_cnt"] == "0":
        return "0"
    if r["wl_cnt"] == "1":
        i = int(r["wl_idx"])
        return f"bit {i} = SA {i // 16} * 16 + ROW {i % 16}"
    return f"plane b{r['wl_plane']}" if int(r["wl_plane"]) >= 0 else "other"


def v_bl(r):
    if r["bl_cnt"] == "0":
        return "0"
    if r["bl_cnt"] == "1":
        i = int(r["bl_idx"])
        return f"bit {i} = PE {i // 64} * 64 + COL {i % 64}"
    k = int(r["bl_colpos"])
    return f"k={k}: BL {k},{16 + k},{32 + k},{48 + k} of each PE" if k >= 0 else "other"


def v_mux(r):
    if r["sel_col_mux"] == "0000":
        return "0"
    k = int(r["sel_col_mux"], 16).bit_length() - 1
    return f"k={k}: 0x{r['sel_col_mux'].upper()}"


# key: (label, kind, value function, group)  group P pad, W wrapper, C controller,
# O controller output, A array model, D digital datapath RTL
SIG = {
    "clk": ("clk", "k", None, "P"),
    "host_cmd": ("host_cmd", "v", lambda r: MODE[r["host_cmd"]], "W"),
    "pulses": ("pulses", "v", lambda r: MODE[r["pulses"]], "O"),
    "pe_state": ("pe_state", "v", lambda r: PE_SHORT[r["pe_state"]], "C"),
    "op_done": ("op_done", "b", lambda r: r["op_done"], "P"),
    "sel_wl": ("sel_WL", "v", v_wl, "O"),
    "sel_bl": ("sel_BL", "v", v_bl, "O"),
    "cell_w": ("cell weight", "v", lambda r: r["cell_w"], "A"),
    "busy": ("busy", "b", lambda r: r["busy"], "C"),
    "wrd": ("weight_read_data", "v", lambda r: r["weight_read_data"], "A"),
    "read_done": ("read_done", "b", lambda r: r["read_done"], "C"),
    "read_data": ("read_data", "v", lambda r: r["read_data"], "C"),
    "read_match": ("read_match", "b", lambda r: r["read_match"], "C"),
    "mux": ("sel_COL_MUX", "v", v_mux, "O"),
    "plane": ("sel_WL", "v", v_wl, "O"),
    "adc2": ("ADC code SA 2", "v", lambda r: r["adc_sa2"], "A"),
    "adc4": ("ADC code SA 4", "v", lambda r: r["adc_sa4"], "A"),
    "adc0": ("ADC code SA 0", "v", lambda r: r["adc_sa0"], "A"),
    "adc15": ("ADC code SA 15", "v", lambda r: r["adc_sa15"], "A"),
    "start": ("start", "b", lambda r: r["start"], "O"),
    "tree_v": ("tree out_valid", "b", lambda r: r["tree_v"], "D"),
    "tree_sum": ("tree sum", "v", lambda r: r["tree_sum"], "D"),
    "dsa_clear": ("dsa_clear", "b", lambda r: r["dsa_clear"], "O"),
    "acc": ("acc_out", "v", lambda r: r["acc"], "D"),
    "act_start": ("act_start", "b", lambda r: r["act_start"], "O"),
    "act_v": ("act_valid", "b", lambda r: r["act_v"], "D"),
    "act_out": ("act_out", "v", lambda r: r["act_out"], "D"),
    "cols": ("columns stored", "v", lambda r: r["cols_captured"], "W"),
}


def segments(R, a, b, keys):
    rows = []
    for i, k in enumerate(keys):
        _, kind, fn, _ = SIG[k]
        if kind == "k":
            continue
        cur, s = None, a
        for c in range(a, b + 1):
            v = fn(R[c])
            if v != cur:
                if cur is not None:
                    rows.append(dict(i=i, a=s, b=c - 1, v=cur))
                cur, s = v, c
        rows.append(dict(i=i, a=s, b=b, v=cur))
    return rows


def windows(ev):
    p, e, r, i1, i2 = ev["prog"], ev["erase"], ev["read"], ev["inf1"], ev["inf2"]
    pe_keys = ["clk", "host_cmd", "pe_state", "op_done", "pulses", "sel_wl", "sel_bl", "cell_w", "busy"]
    inf_keys = ["clk", "mux", "plane", "adc2", "adc4", "start", "tree_v", "tree_sum", "dsa_clear", "acc",
                "act_start", "act_v", "act_out", "cols"]
    c7 = i1["inf_on"] + 7 * T_COL
    c10 = i2["inf_on"] + 10 * T_COL
    inf2_keys = ["clk", "mux", "plane", "adc0", "adc15", "start", "tree_v", "tree_sum", "dsa_clear", "acc",
                 "act_start", "act_v", "act_out"]
    return {
        "full_prog": (p["accept"] - 2, p["idle"] + 2, pe_keys, p["accept"]),
        "full_erase": (e["accept"] - 2, e["idle"] + 2, pe_keys, e["accept"]),
        "full_read": (r["accept"] - 2, r["idle"] + 2,
                      ["clk", "host_cmd", "pulses", "sel_wl", "sel_bl", "op_done", "wrd", "read_done",
                       "read_data", "read_match", "busy"], r["accept"]),
        "full_inf1_k7": (c7 - 2, c7 + 13, inf_keys, c7),
        "full_inf2_k10": (c10 - 2, c10 + 13, inf2_keys, c10),
    }


META = {
    "full_prog": dict(title="PROG through the array model: 3 pulses, the cell weight goes 0, 1, 2, 3",
                      sub="Cell PE 1, SA 2, ROW 5, COL 7 (sel_WL bit 37, sel_BL bit 71), pulse_num 3, pulse_width 5. Cycle 0 = accept.",
                      marks=[(0, "m-accept", "accept")]),
    "full_erase": dict(title="ERASE through the array model: 2 pulses, the cell weight goes 3, 2, 1",
                       sub="Same cell, pulse_num 2, pulse_width 2. Cycle 0 = accept.",
                       marks=[(0, "m-accept", "accept")]),
    "full_read": dict(title="READ: the array model returns weight 1, the controller reports a match",
                      sub="Same cell, expected weight 1 in the payload. Cycle 0 = accept.",
                      marks=[(0, "m-accept", "accept")]),
    "full_inf1_k7": dict(title="INF 1, column k=7 of PE 1: ADC codes, tree sum, DSA and activation from the RTL",
                         sub="Tree 4 = ADC 0 of the 16 SAs of PE 1 (output 71). Pixel p = p. Cycle 0 = first plane (b7) of k=7.",
                         marks=[(0, "m-b7", "b7 of k=7"), (8, "m-b7-next", "b7 of k=8"), (10, "m-act", "act_valid")]),
    "full_inf2_k10": dict(title="INF 2, column k=10 of PE 1: 4-bit pixels, so planes b7 to b4 are empty",
                          sub="Same tree 4 (output 74). Two of its 16 ADC inputs shown. Cycle 0 = first plane (b7) of k=10.",
                          marks=[(0, "m-b7", "b7 of k=10"), (8, "m-b7-next", "b7 of k=11"), (10, "m-act", "act_valid")]),
}


def tree_latency(R, ic, phase):
    """Rows from start to tree out_valid in the trace: 1, 0, or None if neither fits."""
    for lat in (1, 0):
        if all(R[c + lat]["tree_v"] == R[c]["start"] for c in ic if c + lat in R and R[c + lat]["phase"] == phase):
            return lat
    return None


# ----------------------------------------------------------------------------
# Doc tables
# ----------------------------------------------------------------------------
def doc_tables(R, ev, ref):
    out = []
    r1 = ref[1]
    out.append("## INF 1 column k=7, tree 4 (PE 1, ADC 0) -> output 71\n")
    out.append("| Plane | Cycle | bit of pixel 37 (SA 2 ROW 5) | bit of pixel 71 (SA 4 ROW 7) | ADC SA 2 | ADC SA 4 | tree sum | acc_out after |")
    out.append("|---|---|---|---|---|---|---|---|")
    st = [c for c in sorted(R) if R[c]["phase"] == "inf1" and R[c]["start"] == "1"]
    L = ev["inf1"]["last_pixel"]
    lat = ev["inf1"].get("tree_lat")
    lat = 1 if lat is None else lat
    for j in range(8):
        i = 7 * 8 + j
        b = 7 - j
        c = st[i]
        out.append(f"| b{b} | {c - 1 - L} | {(37 >> b) & 1} | {(71 >> b) & 1} | {R[c]['adc_sa2']} | {R[c]['adc_sa4']} | "
                   f"{R[c + lat]['tree_sum']} | {R[c + lat + 1]['acc']} |")
    out.append(f"\nact_out = {r1.out[71]} (reference 37 + 71 = 108)\n")
    for n in (1, 2):
        rf = ref[n]
        sat = sum(x == 255 for x in rf.out)
        zero = sum(x == 0 for x in rf.out)
        out.append(f"## INF {n}: {256 - sat - zero} outputs in 1..254, {sat} saturated, {zero} zero, "
                   f"{rf.clipped} ADC codes clipped (of 32768 used)")
        for pe in range(4):
            out.append(f"PE {pe} cols 0-15: " + " ".join(str(x) for x in rf.out[pe * 64: pe * 64 + 16]))
        out.append("")
    return "\n".join(out) + "\n"


def frame35(data, cmd):
    """35-bit frame {host_data, host_cmd} as bits 34:32 _ 31:16 _ 15:0, e.g. 0x7_F800_0004."""
    v = (data << 3) | cmd
    return f"0x{v >> 32:X}_{(v >> 16) & 0xFFFF:04X}_{v & 0xFFFF:04X}"


def groups(hexstr):
    """256-bit value (64 hex digits, bit 255 first) as 16 groups of 4."""
    return " ".join(hexstr[i:i + 4].upper() for i in range(0, 64, 4))


def plane_bits(pix, b):
    return "".join(str((pix[p] >> b) & 1) for p in range(255, -1, -1))


def input_data(ck, ev, ref):
    """Checks and doc tables for the INF input data: SPI pixel frames and the
    bit-planes on sel_WL, both read from the logs the test bench writes."""
    frames = list(csv.DictReader(open(OUT / "frames.csv")))
    sels = list(csv.DictReader(open(OUT / "inf_selectors.csv")))
    out = []
    for n in (1, 2):
        pix, ph, on = ref[n].pix, f"inf{n}", ev[f"inf{n}"]["inf_on"]
        fr = [f for f in frames if f["phase"] == ph]
        ok = (len(fr) == 257 and fr[0]["host_cmd"] == "4" and int(fr[0]["host_data"], 16) == 0
              and all(int(f["host_data"], 16) >> 24 == pix[k] and f["ctrl_valid"] == "1"
                      for k, f in enumerate(fr[1:])))
        ck(ph, ok, "SPI frames: start frame, then 256 pixel frames with pixel k in host_data[31:24], all accepted")
        planes, bad = 0, 0
        for s in sels:
            d = int(s["cyc"]) - on
            if s["phase"] != ph or not 0 <= d <= NCOL * T_COL:
                continue
            # 16 x 8 plane cycles back to back, then the tree-sample cycle of
            # the last b0 (rows already on b7)
            b = 7 - d % T_COL if d < NCOL * T_COL else 7
            want = int(plane_bits(pix, b), 2)
            bad += int(s["sel_wl"], 16) != want
            planes += d < NCOL * T_COL
        ck(ph, planes == 128 and bad == 0,
           f"sel_WL = bit-plane of the 256 pixels in all 129 INF cycles, 8 per column back to back "
           f"({planes} plane cycles, {bad} differ)")

        out.append(f"## INF {n}: pixel frames\n")
        out.append("| Pixel k | Word line (SA, ROW) | Value | Bits b7..b0 | host_data | cmd | 35-bit frame |")
        out.append("|---|---|---|---|---|---|---|")
        out.append(f"| start | - | - | - | 0x0000_0000 | 100 | {frame35(0, 4)} |")
        for k in (0, 1, 2, 3, 37, 71, 254, 255):
            d = int(fr[k + 1]["host_data"], 16)
            out.append(f"| {k} | {k} (SA {k // 16}, ROW {k % 16}) | {pix[k]} | {pix[k]:08b} | "
                       f"0x{d >> 16:04X}_{d & 0xFFFF:04X} | 100 | {frame35(d, 4)} |")
        out.append(f"\n## INF {n}: pixels 0-15 (SA 0) by bit\n")
        out.append("| Pixel | " + " | ".join(str(p) for p in range(16)) + " |")
        out.append("|---" * 17 + "|")
        out.append("| Value | " + " | ".join(str(pix[p]) for p in range(16)) + " |")
        for b in range(7, -1, -1):
            out.append(f"| b{b} | " + " | ".join(str((pix[p] >> b) & 1) for p in range(16)) + " |")
        out.append(f"\n## INF {n}: sel_WL in the 8 plane cycles of column 0 (from inf_selectors.csv)\n")
        out.append("| Cycle after last pixel | Plane | sel_WL (bits 255 ... 0) |")
        out.append("|---|---|---|")
        L = ev[ph]["last_pixel"]
        for j in range(8):
            s = next(s for s in sels if int(s["cyc"]) == on + j)
            out.append(f"| {on + j - L} | b{7 - j} | {groups(s['sel_wl'])} |")
        out.append("")
    return "\n".join(out) + "\n"


FIELDS = [("payload", 34, 27), ("PE", 26, 25), ("SA", 24, 21), ("ROW", 20, 17),
          ("COL", 16, 11), ("reserved", 10, 3), ("cmd", 2, 0)]


def pixel_frame(R, ck, pixel=254, phase="inf1"):
    """The 35 bits of one INF pixel frame as sampled on mosi at the sclk rises."""
    fr = [f for f in csv.DictReader(open(OUT / "frames.csv")) if f["phase"] == phase]
    a, prev = int(fr[pixel + 1]["cyc"]), int(fr[pixel]["cyc"])
    fall = min(c for c in R if prev < c < a and R[c]["csn"] == "0")    # trace may start with csn low
    rises = [c for c in range(fall, a) if R[c]["sclk"] == "1" and R[c - 1]["sclk"] == "0"]
    bits = [int(R[c]["mosi"]) for c in rises]
    word, cmd = int(R[a]["host_data"], 16), int(R[a]["host_cmd"])
    exp = [((word << 3 | cmd) >> b) & 1 for b in range(34, -1, -1)]
    ck(phase, len(bits) == 35 and bits == exp and word >> 24 == pixel,
       f"pixel {pixel} SPI frame: {len(bits)} bits on mosi = {{host_data 0x{word:08X}, cmd {cmd:03b}}}")
    val = {}
    for nm, msb, lsb in FIELDS:
        v = 0
        for b in range(msb, lsb - 1, -1):
            v = v << 1 | bits[34 - b]
        val[nm] = dict(msb=msb, lsb=lsb, v=v, bin=format(v, f"0{msb - lsb + 1}b"))
    return dict(bits=bits, host_data=f"{word:08X}", cmd=cmd, fields=val, accept=a, pixel=pixel,
                frame=frame35(word, cmd))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-sim", action="store_true")
    args = ap.parse_args()
    if not args.no_sim:
        simulate()
    R = {int(r["cyc"]): r for r in csv.DictReader(open(OUT / "trace.csv"))}
    ref = {1: Ref(1), 2: Ref(2)}
    ck, ev = check_all(R, ref)
    (OUT / "input_tables.md").write_text(input_data(ck, ev, ref))
    spi = pixel_frame(R, ck)
    (OUT / "wave_full_spi_pixel.json").write_text(json.dumps(spi))
    hd = spi["host_data"]
    (OUT / "widget_full_spi_pixel.js").write_text(mw.build_spi(
        d=spi, slug="spi-pixel-frame", cmd_name="INF", payload_word="payload (pixel)",
        title=f"The 35-bit SPI frame of pixel {spi['pixel']}, as sampled on mosi",
        sub=(f"INF 1, pixel {spi['pixel']} = 0x{spi['fields']['payload']['v']:02X}. MSB first, one bit per sclk rise. "
             f"Frame = host_data 0x{hd[:4]}_{hd[4:]} followed by cmd 100 = {spi['frame']}.")))
    text = "\n".join(ck.lines) + f"\n\nSUMMARY: {ck.n_pass} passed, {ck.n_fail} failed\n"
    text += "\nEVENTS: " + json.dumps(ev) + "\n"
    (OUT / "checks.txt").write_text(text)
    print(text)
    (OUT / "doc_tables.md").write_text(doc_tables(R, ev, ref))
    mw.OUT = OUT
    for name, (a, b, keys, refc) in windows(ev).items():
        info = dict(name=name, c0=a, c1=b,
                    signals=[dict(key=k, label=SIG[k][0], kind=SIG[k][1], group=SIG[k][3]) for k in keys],
                    rows=segments(R, a, b, keys))
        (OUT / f"wave_{name}.json").write_text(json.dumps(info))
        m = dict(META[name])
        m["ref"] = refc
        mw.META[name] = m
        (OUT / f"widget_{name}.js").write_text(mw.build(name, {}))
    return 0 if ck.n_fail == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
