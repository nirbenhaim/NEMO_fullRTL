"""Whole-chip simulation, one run per mode, with saved waveforms.

    python tb/full_chip/run_modes.py                 # all modes
    python tb/full_chip/run_modes.py prog read       # some modes

For each mode the script runs full_chip_modes_tb with +MODE=<mode> and writes
to tb/full_chip/out/:
    <mode>.wlf        Questa waveform, every signal of the design logged
    <mode>_log.txt    simulation log with the CHECK PASS / FAIL lines
    wave_<mode>.do    wave layout: grouped signals, cursors, zoom
and a summary in summary.txt.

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
MODES = ["prog", "erase", "read", "inf", "inf_random"]

T = "/full_chip_modes_tb"
D = T + "/dut"
W = D + "/u_wrapper"
C = W + "/u_ann_controller"
A = D + "/u_array"

# group name -> list of (path, label, radix); radix None = default (enums show names)
GROUPS = [
    ("Test bench", [
        (T + "/cyc", "clk cycle", "unsigned"),
        (T + "/phase_txt", "phase", "ascii"),
    ]),
    ("1 Chip pads: host SPI", [
        (T + "/clk", "clk", None),
        (T + "/rst_n", "rst_n", None),
        (T + "/csn", "csn", None),
        (T + "/sclk", "sclk", None),
        (T + "/mosi", "mosi", None),
        (T + "/miso", "miso", None),
        (T + "/irq", "irq", None),
    ]),
    ("2 Wrapper: SPI frame to command", [
        (W + "/frame_done_clk", "frame_done_clk", None),
        (W + "/host_valid", "host_valid", None),
        (W + "/host_cmd", "host_cmd", "binary"),
        (W + "/host_data", "host_data", "hexadecimal"),
        (W + "/host_pulse_num", "host_pulse_num", "unsigned"),
        (W + "/host_pulse_width", "host_pulse_width", "unsigned"),
        (W + "/pi_valid_out", "pi_valid_out (word OK)", None),
        (W + "/ctrl_valid", "ctrl_valid (accept)", None),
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
        (W + "/ctrl_busy", "busy", None),
        (C + "/pe_left", "pulses left", "unsigned"),
        (C + "/rd_on", "READ on", None),
        (W + "/ctrl_read_done", "read_done", None),
        (W + "/ctrl_read_data", "read_data", "unsigned"),
        (W + "/ctrl_read_match", "read_match", None),
        (W + "/ctrl_inf_start", "inf_start", None),
        (W + "/ctrl_col_sel", "column position k", "unsigned"),
        (C + "/compute_done", "compute_done", None),
        (W + "/ctrl_error", "error (op_done timeout)", None),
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
        (T + "/cell_weight", "cell PE1 SA2 ROW5 COL7", "unsigned"),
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
    ("8 Wrapper: output buffer and MISO", [
        (W + "/cols_captured", "columns stored", "unsigned"),
        (W + "/result_valid", "result_valid", None),
        (T + "/out_buf[71]", "output 71", "unsigned"),
        (T + "/out_buf", "output buffer, 256 bytes", "unsigned"),
        (W + "/irq_flag", "irq_flag", None),
        (W + "/rsp_is_read", "next MISO frame = READ answer", None),
        (W + "/rsp_word", "next MISO frame = result word", "unsigned"),
        (W + "/miso_word", "miso_word (35 bits)", "hexadecimal"),
    ]),
]

EXPAND = {
    "prog": {"1", "2", "4", "5", "6"},
    "erase": {"1", "2", "4", "5", "6"},
    "read": {"1", "2", "4", "5", "6", "8"},
    "inf": {"4", "5", "6", "7", "8"},
    "inf_random": {"4", "5", "6", "7", "8"},
}


def zoom(mode, marks):
    """Wave window range in ns for each mode."""
    if mode in ("prog", "erase"):
        return marks["accept"] - 100, marks["idle"] - 50
    if mode == "read":
        return marks["read_accept_exp1"] - 100, marks["read_accept_exp1"] + 150
    return marks["last_pixel_accept"] - 100, marks["last_pixel_accept"] + 3100


def wave_do(mode, marks):
    lines = ["onerror {resume}", "quietly WaveActivateNextPane {} 0"]
    for name, sigs in GROUPS:
        exp = "-expand " if name[0] in EXPAND[mode] or name == "Test bench" else ""
        for path, label, radix in sigs:
            r = f"-radix {radix} " if radix else ""
            lines.append(f"add wave -noupdate {exp}-group {{{name}}} -label {{{label}}} {r}{path}")
    lines.append("TreeUpdate [SetDefaultTree]")
    cur = [f"{{{{{k}}} {{{v} ns}} 1}}" for k, v in marks.items() if k != "reset_done"]
    lines.append("WaveRestoreCursors " + " ".join(cur))
    lines.append("configure wave -namecolwidth 300 -valuecolwidth 140 -justifyvalue left -signalnamewidth 0")
    lines.append("configure wave -snapdistance 10 -datasetprefix 0 -rowmargin 4 -childrowmargin 2 -timelineunits ns")
    a, b = zoom(mode, marks)
    lines.append(f"WaveRestoreZoom {{{a} ns}} {{{b} ns}}")
    lines.append("update")
    return "\n".join(lines) + "\n"


def main():
    modes = sys.argv[1:] or MODES
    OUT.mkdir(parents=True, exist_ok=True)
    c = ["vlog", "-sv", "-work", "work", "-f", "tb/full_chip/full_chip_modes_tb.f"]
    print("Running:", " ".join(c))
    if subprocess.run(c, cwd=ROOT, stdout=subprocess.DEVNULL).returncode != 0:
        sys.exit("compile failed")
    summary = []
    for m in modes:
        log = OUT / f"{m}_log.txt"
        c = ["vsim", "-c", "work.full_chip_modes_tb", "-voptargs=+acc", f"+MODE={m}",
             "-wlf", str(OUT / f"{m}.wlf"), "-l", str(log),
             "-do", "log -r /*; run -all; quit -f"]
        print("Running:", m)
        subprocess.run(c, cwd=ROOT, stdout=subprocess.DEVNULL)
        text = log.read_text(errors="replace")
        marks = {}
        for mm in re.finditer(r"^# MARK (\S+) (\d+)", text, re.M):
            marks[mm.group(1)] = int(mm.group(2)) // 1000          # ps -> ns
        res = re.search(r"^# RESULT .*$", text, re.M)
        res = res.group(0)[2:] if res else f"RESULT {m} FAIL (no result line, see {log.name})"
        fails = [l[2:] for l in text.splitlines() if l.startswith("# CHECK FAIL")]
        errs = re.search(r"Errors: (\d+)", text)
        if errs and int(errs.group(1)) > 0:
            res += f"  ({errs.group(1)} simulator errors)"
        (OUT / f"wave_{m}.do").write_text(wave_do(m, marks) if marks else "")
        summary.append(res)
        summary += ["   " + f for f in fails]
        print("  ", res)
        for f in fails:
            print("     ", f)
    (OUT / "summary.txt").write_text("\n".join(summary) + "\n")
    return 0 if all(" PASS " in s for s in summary if s.startswith("RESULT")) else 1


if __name__ == "__main__":
    sys.exit(main())
