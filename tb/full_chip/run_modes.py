"""Whole-chip simulation, one run per test, with saved waveforms.

    python tb/full_chip/run_modes.py                 # all tests
    python tb/full_chip/run_modes.py prog read       # some tests
    python tb/full_chip/run_modes.py random --seed 7 # the random test with another seed

For each test the script runs full_chip_modes_tb with +MODE=<test> and writes
to tb/full_chip/out/:
    <test>.wlf        Questa waveform, every signal of the design logged
    <test>_log.txt    simulation log; every check line is tagged [<test> | <step>]
    wave_<test>.do    wave layout: grouped signals, cursors, zoom
and summary.txt: one table of all tests, then every check, grouped by test and
step.

Open a waveform from the repository root:
    vsim -view tb/full_chip/out/prog.wlf -do tb/full_chip/out/wave_prog.do
"""
import re
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
OUT = HERE / "out"

# test -> (group, what it does); the order is the order of the summary
TESTS = {
    "prog":            ("Modes", "PROG of one cell: 3 pulses x 5 cycles, weight 0 -> 3"),
    "erase":           ("Modes", "ERASE of the same cell: 2 pulses x 2 cycles, weight 3 -> 1"),
    "read":            ("Modes", "READ with expected weight 1 (match) and 2 (mismatch), answer over MISO"),
    "inf":             ("Modes", "INF with weight set A and pixel p = p; all 256 outputs, SPI readback, PISO"),
    "inf_random":      ("Modes", "INF with random sparse weights and 4-bit pixels, ADC clipping"),
    "piso":            ("Modes", "INF set B, wave zoomed on the PISO stream of the result"),
    "timeout_op_done": ("Errors", "op_done never comes: watchdog after 4096 cycles in PROG set-up, PROG ack and READ"),
    "timeout_collect": ("Errors", "host stops after 10 pixels: collection watchdog after 2^20 cycles, then a good INF"),
    "bad_frames":      ("Errors", "frames the chip must drop: reserved bits set, pulse_num / pulse_width = 0, HIZ"),
    "busy_frame":      ("Errors", "a PROG and a READ arrive while a long PROG runs: both ignored"),
    "reset_mid":       ("Errors", "rst_n during a PROG pulse train and during INF compute, then normal operation"),
    "op_done_high":    ("Errors", "op_done stuck high (open question O1): READ lasts 1 cycle, PROG unaffected"),
    "saturation":      ("Edges", "weight saturation at 15 and 0, pulse_width 1 and 255, pulse_num 255"),
    "inf_extremes":    ("Edges", "INF with all weights 15 / pixels 255, and all-zero inputs"),
    "full_flow":       ("Flow", "PROG -> READ -> ERASE -> READ -> INF -> INF in one run: state, result_valid, irq"),
    "random":          ("Flow", "40 random PROG / ERASE / READ on random cells and 3 random INFs (seed)"),
}

T = "/full_chip_modes_tb"
D = T + "/dut"
W = D + "/u_wrapper"
C = W + "/u_ann_controller"
A = D + "/u_array"

# group name -> list of (path, label, radix); radix None = default (enums show names)
GROUPS = [
    ("0 Test", [
        (T + "/test_txt", "test step", "ascii"),
        (T + "/cyc", "clk cycle", "unsigned"),
        (T + "/od_mode", "op_done model", None),
    ]),
    ("1 Chip pads: host SPI", [
        (T + "/clk", "clk", None),
        (T + "/rst_n", "rst_n", None),
        (T + "/csn", "csn", None),
        (T + "/sclk", "sclk", None),
        (T + "/mosi", "mosi", None),
        (T + "/miso", "miso", None),
        (T + "/irq", "irq", None),
        (T + "/piso_out", "piso_out", None),
    ]),
    ("2 Wrapper: SPI frame to command", [
        (W + "/frame_done_clk", "frame_done_clk", None),
        (W + "/host_valid", "host_valid", None),
        (W + "/host_cmd", "host_cmd", "binary"),
        (W + "/host_data", "host_data", "hexadecimal"),
        (W + "/host_data[31:24]", "host_data[31:24] pulse_num (PROG/ERASE) | pixel (INF) | exp. weight in [27:24] (READ)", "unsigned"),
        (W + "/host_data[23:22]", "host_data[23:22] PE", "unsigned"),
        (W + "/host_data[21:18]", "host_data[21:18] SA", "unsigned"),
        (W + "/host_data[17:14]", "host_data[17:14] ROW", "unsigned"),
        (W + "/host_data[13:8]", "host_data[13:8] COL", "unsigned"),
        (W + "/host_data[7:0]", "host_data[7:0] pulse_width (PROG/ERASE) | reserved, 0 (READ/INF)", "unsigned"),
        (W + "/host_pulse_num", "host_pulse_num", "unsigned"),
        (W + "/host_pulse_width", "host_pulse_width", "unsigned"),
        (W + "/pi_valid_out", "pi_valid_out (word OK)", None),
        (W + "/ctrl_valid", "ctrl_valid (to controller)", None),
    ]),
    ("3 Wrapper: input buffer", [
        (W + "/buf_read_write", "buf_read_write", None),
        (W + "/buf_reg_add", "buf_reg_add", "unsigned"),
        (W + "/buf_data_to_buf", "buf_data_to_buf", "unsigned"),
        (C + "/pixel_cnt", "pixel_cnt", "unsigned"),
    ]),
    ("4 Controller", [
        (C + "/state", "state", None),
        (C + "/pe_state", "pe_state", None),
        (C + "/accept", "accept", None),
        (W + "/ctrl_busy", "busy", None),
        (C + "/pe_left", "pulses left", "unsigned"),
        (C + "/rd_on", "READ on", None),
        (W + "/ctrl_read_done", "read_done", None),
        (W + "/ctrl_read_data", "read_data", "unsigned"),
        (W + "/ctrl_read_match", "read_match", None),
        (W + "/ctrl_inf_start", "inf_start", None),
        (W + "/ctrl_col_sel", "column position k", "unsigned"),
        (C + "/compute_done", "compute_done", None),
        (C + "/wd_cnt", "watchdog counter", "unsigned"),
        (W + "/ctrl_error", "error (op_timeout)", None),
    ]),
    ("5 Analog interface (wrapper <-> analog core)", [
        (T + "/pulses_mode", "pulses (mode)", None),
        (W + "/pulses", "pulses [2:0]", "binary"),
        (D + "/analog_data_clk", "analog_data_clk", None),
        (W + "/sel_WL", "sel_WL [255:0]", "hexadecimal"),
        (T + "/sel_wl_bit", "sel_WL lowest bit", "decimal"),
        (T + "/sel_wl_count", "sel_WL bits on", "unsigned"),
        (T + "/inf_plane", "INF bit-plane on sel_WL", "decimal"),
        (W + "/sel_BL", "sel_BL [255:0]", "hexadecimal"),
        (T + "/sel_bl_bit", "sel_BL lowest bit", "decimal"),
        (T + "/sel_bl_count", "sel_BL bits on", "unsigned"),
        (W + "/sel_COL_MUX", "sel_COL_MUX", "hexadecimal"),
        (T + "/inf_col_pos", "INF column position", "decimal"),
        (T + "/op_done", "op_done (from analog)", None),
        (W + "/weight_read_data", "weight_read_data (from analog)", "unsigned"),
    ]),
    ("6 Analog model: cells and ADCs", [
        (T + "/cell_weight", "weight of the addressed cell", "unsigned"),
        (A + "/sel_idx", "selected cell index", "decimal"),
        (T + "/adc_probe", "ADC 0 of SA 0..15 in PE 1 (tree 4 inputs)", "unsigned"),
        (A + "/adc_clip_cnt", "ADC codes clipped", "unsigned"),
    ]),
    ("7 Digital RTL: tree, DSA, activation", [
        (W + "/start", "start", None),
        (W + "/dsa_clear", "dsa_clear", None),
        (W + "/act_start", "act_start", None),
        (D + "/tree_result_valid", "tree out_valid [15:0]", "binary"),
        (T + "/tree_sum[4]", "tree 4 sum", "unsigned"),
        (T + "/tree_acc[4]", "tree 4 acc_out (DSA)", "unsigned"),
        (D + "/act_valid", "act_valid [15:0]", "binary"),
        (T + "/tree_act[4]", "tree 4 act_out", "unsigned"),
        (T + "/tree_sum", "tree sum, all 16", "unsigned"),
        (T + "/tree_acc", "acc_out, all 16", "unsigned"),
        (T + "/tree_act", "act_out, all 16", "unsigned"),
    ]),
    ("8 Wrapper: output buffer, MISO, PISO", [
        (W + "/cols_captured", "columns stored", "unsigned"),
        (W + "/result_valid", "result_valid", None),
        (T + "/out_buf[71]", "output 71", "unsigned"),
        (T + "/out_buf", "output buffer, 256 bytes", "unsigned"),
        (W + "/irq_flag", "irq_flag", None),
        (W + "/rsp_is_read", "next MISO frame = READ answer", None),
        (W + "/rsp_word", "next MISO frame = result word", "unsigned"),
        (W + "/miso_word", "miso_word (35 bits)", "hexadecimal"),
        (W + "/piso_running", "PISO running", None),
        (W + "/piso_cnt", "PISO bit counter", "unsigned"),
        (T + "/piso_cap", "bits seen on piso_out", "hexadecimal"),
    ]),
]

PULSE = {"1", "2", "4", "5", "6"}
INF = {"4", "5", "6", "7", "8"}
EXPAND = {
    "prog": PULSE, "erase": PULSE, "saturation": PULSE, "busy_frame": PULSE | {"2"},
    "read": PULSE | {"8"}, "op_done_high": PULSE,
    "inf": INF, "inf_random": INF, "inf_extremes": INF, "piso": {"1", "8"},
    "timeout_op_done": {"4", "5"}, "timeout_collect": {"3", "4", "5"},
    "bad_frames": {"2", "4", "5"}, "reset_mid": {"1", "4", "5", "7", "8"},
    "full_flow": {"4", "5", "8"}, "random": {"4", "5", "6"},
}


def wave_do(test, marks, zoom):
    lines = ["onerror {resume}", "quietly WaveActivateNextPane {} 0"]
    for name, sigs in GROUPS:
        exp = "-expand " if name[0] in EXPAND.get(test, set()) | {"0", "2"} else ""
        for path, label, radix in sigs:
            r = f"-radix {radix} " if radix else ""
            lines.append(f"add wave -noupdate {exp}-group {{{name}}} -label {{{label}}} {r}{{{path}}}")
    lines.append("TreeUpdate [SetDefaultTree]")
    cur = [f"{{{{{k}}} {{{v} ns}} 1}}" for k, v in marks if k != "reset_done"]
    if cur:
        lines.append("WaveRestoreCursors " + " ".join(cur))
    lines.append("configure wave -namecolwidth 460 -valuecolwidth 160 -justifyvalue left -signalnamewidth 0")
    lines.append("configure wave -snapdistance 10 -datasetprefix 0 -rowmargin 4 -childrowmargin 2 -timelineunits ns")
    if zoom:
        lines.append(f"WaveRestoreZoom {{{zoom[0]} ns}} {{{zoom[1]} ns}}")
    lines.append("update")
    return "\n".join(lines) + "\n"


def parse(test, text):
    """Steps with their checks, marks, zoom and the result line of one log."""
    steps, marks, zoom = [], [], None
    for line in text.splitlines():
        if not line.startswith("# "):
            continue
        line = line[2:]
        m = re.match(r"SECTION \S+ \| (.*)", line)
        if m:
            steps.append([m.group(1), []])
            continue
        m = re.match(r"CHECK (PASS|FAIL) \[\S+ \| (.*?)\] (.*)", line)
        if m:
            if not steps or steps[-1][0] != m.group(2):
                steps.append([m.group(2), []])
            steps[-1][1].append((m.group(1), m.group(3)))
            continue
        m = re.match(r"MARK (\S+) (\d+)", line)
        if m:
            marks.append((m.group(1), int(m.group(2)) // 1000))          # ps -> ns
            continue
        m = re.match(r"ZOOM (\d+) (\d+)", line)
        if m and zoom is None:
            zoom = (int(m.group(1)) // 1000, int(m.group(2)) // 1000)
    res = re.search(r"^# RESULT \S+ (PASS|FAIL)(.*)$", text, re.M)
    errs = re.search(r"Errors: (\d+)", text)
    status = res.group(1) if res else "FAIL"
    if errs and int(errs.group(1)) > 0:
        status = "FAIL"
    steps = [s for s in steps if s[1]]                                  # drop steps without checks
    n_pass = sum(c[0] == "PASS" for s in steps for c in s[1])
    n_all = sum(len(s[1]) for s in steps)
    if not res:
        steps.append(["no RESULT line: the simulation did not finish", [("FAIL", "see the log")]])
    return status, n_pass, n_all, steps, marks, zoom


def write_summary(results):
    lines = ["Whole-chip tests (tb/full_chip). One simulation per test; every check below is",
             "tagged with its test and step. Waveform of a test:",
             "    vsim -view tb/full_chip/out/<test>.wlf -do tb/full_chip/out/wave_<test>.do", ""]
    w = max(len(t) for t in results)
    lines.append(f"{'test':<{w}}  result  checks   what it does")
    lines.append(f"{'-' * w}  ------  -------  {'-' * 60}")
    for t, (status, n_pass, n_all, _) in results.items():
        lines.append(f"{t:<{w}}  {status:<6}  {n_pass:>3}/{n_all:<3}  [{TESTS[t][0]}] {TESTS[t][1]}")
    tot_p = sum(r[1] for r in results.values())
    tot = sum(r[2] for r in results.values())
    lines.append(f"{'total':<{w}}  {'PASS' if tot_p == tot else 'FAIL':<6}  {tot_p:>3}/{tot:<3}")
    for t, (status, n_pass, n_all, steps) in results.items():
        lines += ["", "=" * 100, f"TEST {t}: {status} {n_pass}/{n_all}   {TESTS[t][1]}",
                  f"  log: tb/full_chip/out/{t}_log.txt   waveform: tb/full_chip/out/{t}.wlf", "=" * 100]
        for i, (name, checks) in enumerate(steps, 1):
            lines.append(f"  Step {i}: {name}")
            for st, msg in checks:
                lines.append(f"    {st}  {msg}")
    (OUT / "summary.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")


def main():
    args = sys.argv[1:]
    seed = None
    if "--seed" in args:
        i = args.index("--seed")
        seed = args[i + 1]
        del args[i:i + 2]
    tests = args or list(TESTS)
    for t in tests:
        if t not in TESTS:
            sys.exit(f"unknown test {t}; tests: {' '.join(TESTS)}")
    OUT.mkdir(parents=True, exist_ok=True)
    c = ["vlog", "-sv", "-work", "work", "-f", "tb/full_chip/full_chip_modes_tb.f"]
    print("Compiling:", " ".join(c))
    if subprocess.run(c, cwd=ROOT, stdout=subprocess.DEVNULL).returncode != 0:
        sys.exit("compile failed")

    # keep the results of tests not run now, so summary.txt always lists all of them
    results = {}
    for t in TESTS:
        log = OUT / f"{t}_log.txt"
        if t not in tests and log.exists():
            status, n_pass, n_all, steps, _, _ = parse(t, log.read_text(errors="replace"))
            results[t] = (status, n_pass, n_all, steps)

    for t in tests:
        log = OUT / f"{t}_log.txt"
        c = ["vsim", "-c", "work.full_chip_modes_tb", "-voptargs=+acc", f"+MODE={t}",
             "-wlf", str(OUT / f"{t}.wlf"), "-l", str(log), "-do", "log -r /*; run -all; quit -f"]
        if seed and t == "random":
            c.insert(4, f"+SEED={seed}")
        print(f"Running {t:<16}", end="", flush=True)
        subprocess.run(c, cwd=ROOT, stdout=subprocess.DEVNULL)
        status, n_pass, n_all, steps, marks, zoom = parse(t, log.read_text(errors="replace"))
        (OUT / f"wave_{t}.do").write_text(wave_do(t, marks, zoom))
        results[t] = (status, n_pass, n_all, steps)
        print(f"{status} {n_pass}/{n_all}")
        for name, checks in steps:
            for st, msg in checks:
                if st == "FAIL":
                    print(f"    FAIL [{name}] {msg}")

    results = {t: results[t] for t in TESTS if t in results}
    write_summary(results)
    print(f"\nSummary: {OUT / 'summary.txt'}")
    return 0 if all(r[0] == "PASS" for r in results.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
