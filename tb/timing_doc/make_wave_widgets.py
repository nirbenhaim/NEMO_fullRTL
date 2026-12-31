"""Turn tb/timing_doc/out/wave_<win>.json into a waveform widget module
(SVG drawn from the trace rows) for the timing document.

    python tb/timing_doc/make_wave_widgets.py            # writes out/widget_<win>.js
"""
import json
from pathlib import Path

OUT = Path(__file__).resolve().parent / "out"

# per window: reference cycle (shown as 0 on the ruler), title, subtitle,
# markers (cycle, id, words)
META = {
    "entry": dict(ref="accept", title="A command is accepted 3 clk cycles after the last SPI clock edge",
                  sub="PROG frame, last 4 of its 35 bits. host_data = 0x0349_4705 (pulse_num 3, PE 1, SA 2, ROW 5, COL 7, pulse_width 5), cmd = 010. Cycle 0 = accept.",
                  marks=[(-3, "m-last-sclk", "last sclk rise"), (0, "m-accept", "accept")]),
    "prog": dict(ref="accept", title="PROG: 3 pulses of 5 cycles, started by op_done, selectors held throughout",
                 sub="pulse_num = 3, pulse_width = 5, cell PE 1, SA 2, ROW 5, COL 7: sel_WL bit 37, sel_BL bit 71. Cycle 0 = accept.",
                 marks=[(0, "m-accept", "accept"), (4, "m-first", "1st pulse")]),
    "erase": dict(ref="accept", title="ERASE: same sequence as PROG, 2 pulses of 2 cycles",
                  sub="pulse_num = 2, pulse_width = 2, same cell (sel_WL bit 37, sel_BL bit 71). Cycle 0 = accept.",
                  marks=[(0, "m-accept", "accept"), (4, "m-first", "1st pulse")]),
    "read": dict(ref="accept", title="READ: mode READ from accept + 2 until op_done, result one cycle later",
                 sub="Same cell (sel_WL bit 37, sel_BL bit 71), expected weight 1 (payload 0x01). Cycle 0 = accept.",
                 marks=[(0, "m-accept", "accept"), (5, "m-opdone", "op_done")]),
    "inf_start": dict(ref="last_pixel", title="INF: one cycle per bit-plane, 8-cycle columns back to back",
                      sub="Last pixel (pixel 255 = 0xFF) to the start of column position k=2. Column 0 finishes (act_start, act_valid) while column 1 converts. Cycle 0 = last pixel accepted.",
                      marks=[(0, "m-last-pixel", "last pixel"), (2, "m-inf-on", "INF on, k=0"),
                             (10, "m-col1", "k=1"), (18, "m-col2", "k=2")]),
    "inf_end": dict(ref="compute_done", title="INF end: column 15, the 4-cycle tail, compute_done, back to idle",
                    sub="Column position k=15 to S_IDLE. After b0 of k=15: one INF cycle for its tree sample, then HIZ while column 15 is activated and stored. Cycle 0 = compute_done.",
                    marks=[(-11, "m-col15", "k=15"), (-3, "m-last-inf", "last INF cycle"), (0, "m-done", "compute_done")]),
}

GROUP_COLOR = {"P": "var(--cds-chart-categorical-1)", "W": "var(--cds-chart-categorical-2)",
               "C": "var(--cds-chart-categorical-3)", "O": "var(--cds-chart-categorical-4)",
               "A": "var(--cds-chart-categorical-5)", "D": "var(--cds-chart-categorical-6)"}
GROUP_WORD = {"P": "wrapper pad", "W": "wrapper internal", "C": "controller internal",
              "O": "controller output", "A": "array model", "D": "digital RTL"}
QUIET = {"0", "-", "HIZ", "HIZ 000", "IDLE"}


def build(name, events):
    w = json.loads((OUT / f"wave_{name}.json").read_text())
    m = META[name]
    ref = m["ref"]
    sigs = w["signals"]
    c0, c1 = w["c0"], w["c1"]
    n = c1 - c0 + 1
    x0, x1 = 184, 976
    rh, y_rows = 30, 120
    H = y_rows + rh * len(sigs) + 8
    rows = []
    for r in w["rows"]:
        s = sigs[r["i"]]
        rows.append("{i:%d,k:'%s',g:'%s',a:%d,b:%d,v:'%s'}" % (r["i"], s["kind"], s["group"], r["a"], r["b"], r["v"]))
    groups_used = []
    for s in sigs:
        if s["kind"] != "k" and s["group"] not in groups_used:
            groups_used.append(s["group"])
    order = [g for g in "PWCOAD" if g in groups_used]

    names = []
    for i, s in enumerate(sigs):
        y = y_rows + i * rh + rh // 2
        col = GROUP_COLOR[s["group"]]
        names.append(f"<g data-claude-anchor='sig-{s['key']}'><rect x='24' y='{y - 7}' width='4' height='14' rx='2' fill='{col}'/>"
                     f"<text data-claude-text-id='n-{s['key']}' x='36' y='{y + 4}' fontSize='13.5' fill={{ink}}>{s['label']}</text></g>")
    legend = []
    lx = 24
    for g in order:
        legend.append(f"<rect x='{lx}' y='58' width='11' height='11' rx='2' fill='{GROUP_COLOR[g]}'/>"
                      f"<text data-claude-text-id='lg-{g}' x='{lx + 15}' y='68' fontSize='12.5' fill={{quiet}}>{GROUP_WORD[g]}</text>")
        lx += 15 + int(len(GROUP_WORD[g]) * 7) + 20
    marks = []
    mk = [(x0 + (ref + rc - c0) * (x1 - x0) / n, mid, words) for (rc, mid, words) in m["marks"]
          if c0 <= ref + rc <= c1]
    for j, (x, mid, words) in enumerate(mk):
        close_right = j + 1 < len(mk) and mk[j + 1][0] - x < 130
        anchor = "end" if (close_right or x > 880) else "start"
        tx = x - 4 if anchor == "end" else x + 4
        marks.append(f"<g data-claude-anchor='{mid}'><line x1='{x:.1f}' x2='{x:.1f}' y1='80' y2='{H - 8}' stroke={{accent}} strokeWidth='1.25' strokeDasharray='4 4'/>"
                     f"<text data-claude-text-id='{mid}' x='{tx:.1f}' y='90' textAnchor='{anchor}' fontSize='12.5' fontWeight='600' fill={{ink}}>{words}</text></g>")
    step = 1 if n <= 24 else 2 if n <= 48 else 5
    code = (
        "export default () => <claude.Visualize data-claude-component='wave-" + name.replace("_", "-") + "' "
        "sources={{rows:{kind:'data', data:[" + ",".join(rows) + "]}}}>{({rows, datum}) => { "
        f"const c0 = {c0}, n = {n}, ref = {ref}, x0 = {x0}, x1 = {x1}, rh = {rh}, yr = {y_rows}; "
        "const cw = (x1 - x0) / n, X = c => x0 + (c - c0) * cw, Y = i => yr + i * rh + rh / 2; "
        "const ink = 'var(--cds-text-primary)', quiet = 'var(--cds-text-secondary)', grid = 'var(--cds-chart-grid)', edge = 'var(--cds-chart-axis)', accent = 'var(--cds-chart-status-warning)'; "
        "const colOf = g => `var(--cds-chart-categorical-${'PWCOAD'.indexOf(g) + 1})`; "
        "const quietV = v => v === '0' || v === '-' || v === 'HIZ' || v === 'HIZ 000' || v === 'IDLE'; "
        "const cyc = Array.from({length: n}, (_, j) => c0 + j); "
        f"const ticks = cyc.filter(c => (c - ref) % {step} === 0); "
        "const clkRow = " + str(next((i for i, s in enumerate(sigs) if s["kind"] == "k"), -1)) + "; "
        "const clkPath = cyc.map(c => `M${X(c)} ${Y(clkRow) + 7}V${Y(clkRow) - 7}H${X(c) + cw / 2}V${Y(clkRow) + 7}H${X(c + 1)}`).join(''); "
        "const mark = r => { const xa = X(r.a), xb = X(r.b + 1), y = Y(r.i), c = colOf(r.g); "
        "if (r.k === 'b') { const yv = r.v === '1' ? y - 7 : y + 7; return <path key={`${r.i}-${r.a}`} d={`M${xa} ${r.a > c0 ? y - 7 : yv}V${yv}M${xa} ${r.a > c0 ? y + 7 : yv}V${yv}H${xb}`} fill='none' stroke={c} strokeWidth='1.5' {...datum(r, 'v')}/>; } "
        "if (r.k === 'c') { const d = Array.from({length: r.b - r.a + 1}, (_, j) => r.a + j).map(cc => r.v === '1' ? `M${X(cc)} ${y + 7}H${X(cc) + cw / 2}V${y - 7}H${X(cc + 1)}V${y + 7}` : `M${X(cc)} ${y + 7}H${X(cc + 1)}`).join(''); return <path key={`${r.i}-${r.a}`} d={d} fill='none' stroke={c} strokeWidth='1.5' {...datum(r, 'v')}/>; } "
        "const dd = Math.min(3, (xb - xa) / 2), fits = (xb - xa) >= r.v.length * 6.6 + 4; "
        "return <g key={`${r.i}-${r.a}`}><polygon points={`${xa},${y} ${xa + dd},${y - 7} ${xb - dd},${y - 7} ${xb},${y} ${xb - dd},${y + 7} ${xa + dd},${y + 7}`} fill={quietV(r.v) ? 'none' : c} fillOpacity={quietV(r.v) ? 1 : 0.14} stroke={c} strokeWidth='1.25' {...datum(r, 'v')}/>"
        "{fits ? <text x={(xa + xb) / 2} y={y + 4} textAnchor='middle' fontSize='12' fill={quietV(r.v) ? quiet : ink} {...datum(r, 'v')}>{r.v}</text> : null}</g>; }; "
        f"return <svg viewBox='0 0 1000 {H}' role='img' aria-label='{m['title']}' fontSize='12'>"
        f"<text data-claude-text-id='title' x='24' y='28' fontSize='16' fontWeight='600' fill={{ink}}>{m['title']}</text>"
        f"<text data-claude-text-id='subtitle' x='24' y='48' fontSize='12.5' fill={{quiet}}>{m['sub']}</text>"
        + "".join(legend) +
        "<g data-claude-anchor='cycle-axis'>{cyc.map(c => <line key={c} x1={X(c)} x2={X(c)} y1={yr} y2={yr + rh * " + str(len(sigs)) + "} stroke={grid} strokeWidth='0.75'/>)}"
        "{ticks.map(c => <text key={`t${c}`} x={X(c) + cw / 2} y='112' textAnchor='middle' fontSize='11.5' fill={quiet}>{c - ref}</text>)}</g>"
        "<text data-claude-text-id='axis-name' x='36' y='112' fontSize='11.5' fill={quiet}>clk cycle</text>"
        + "".join(marks) + "".join(names) +
        "<g data-claude-anchor='clock'><path d={clkPath} fill='none' stroke={edge} strokeWidth='1.25'/></g>"
        "<g data-claude-anchor='waves'>{rows.map(r => mark(r))}</g>"
        "</svg>; }}</claude.Visualize>;"
    )
    return code


def build_spi(d=None, title=None, sub=None, payload_word="payload (weight)", cmd_name="PROG",
              slug="spi-frame"):
    """Frame-bit figure. Defaults draw the PROG frame of the wrapper doc."""
    if d is None:
        d = json.loads((OUT / "wave_spi.json").read_text())
    bits = d["bits"]
    x0, x1 = 24, 976
    cw = (x1 - x0) / 35
    words = {"payload": payload_word, "pulse_num": "pulse_num", "pulse_width": "pulse_width", "PE": "PE", "SA": "SA", "ROW": "ROW", "COL": "COL",
             "reserved": "reserved", "cmd": "cmd"}
    fields = []
    for i, (nm, f) in enumerate(d["fields"].items()):
        fields.append("{n:'%s',w:'%s',msb:%d,lsb:%d,v:%d,b:'%s',c:%d}" % (nm, words[nm], f["msb"], f["lsb"], f["v"],
                                                                          f["bin"], i % 4 + 1))
    data = ",".join("{b:%d,v:%d}" % (34 - j, v) for j, v in enumerate(bits))
    if title is None:
        title = "The 35-bit SPI frame of the PROG command, as sampled on mosi"
    if sub is None:
        sub = (f"MSB first, one bit per sclk rise. Frame = host_data 0x{d['host_data'][:4]}_{d['host_data'][4:]} "
               f"followed by cmd 010 = 0x{d['frame'][0]}_{d['frame'][1:5]}_{d['frame'][5:]} (35 bits).")
    code = (
        f"export default () => <claude.Visualize data-claude-component='{slug}' "
        "sources={{bits:{kind:'data', data:[" + data + "]}, fields:{kind:'data', data:[" + ",".join(fields) + "]}}}>"
        "{({bits, fields, datum}) => { "
        f"const x0 = {x0}, cw = {cw:.4f}, X = b => x0 + (34 - b) * cw; "
        "const ink = 'var(--cds-text-primary)', quiet = 'var(--cds-text-secondary)', edge = 'var(--cds-chart-axis)'; "
        "const col = c => `var(--cds-chart-categorical-${c})`; "
        "const hd = b => b >= 3 ? `${b - 3}` : ''; "
        f"return <svg viewBox='0 0 1000 268' role='img' aria-label='{title}' fontSize='12'>"
        f"<text data-claude-text-id='title' x='24' y='28' fontSize='16' fontWeight='600' fill={{ink}}>{title}</text>"
        f"<text data-claude-text-id='subtitle' x='24' y='48' fontSize='12.5' fill={{quiet}}>{sub}</text>"
        "<text data-claude-text-id='lbl-frame' x='24' y='72' fontSize='12' fill={quiet}>frame bit</text>"
        "<text data-claude-text-id='lbl-hd' x='24' y='144' fontSize='12' fill={quiet}>host_data bit</text>"
        "<g data-claude-anchor='bits'>{bits.map(r => <g key={r.b}>"
        "<text x={X(r.b) + cw / 2} y='88' textAnchor='middle' fontSize='11.5' fill={quiet} {...datum(r, 'b')}>{r.b}</text>"
        "<rect x={X(r.b) + 1} y='94' width={cw - 2} height='30' rx='3' fill={r.v ? ink : 'none'} fillOpacity={r.v ? 0.12 : 1} stroke={edge} strokeWidth='1' {...datum(r, 'v')}/>"
        "<text x={X(r.b) + cw / 2} y='114' textAnchor='middle' fontSize='15' fontWeight={r.v ? 700 : 400} fill={r.v ? ink : quiet} {...datum(r, 'v')}>{r.v}</text>"
        "<text x={X(r.b) + cw / 2} y='158' textAnchor='middle' fontSize='11' fill={quiet} {...datum(r, 'b')}>{hd(r.b)}</text></g>)}</g>"
        "<g data-claude-anchor='fields'>{fields.map(f => { const xa = X(f.msb) + 1, xb = X(f.lsb) + cw - 1, xm = (xa + xb) / 2; "
        "return <g key={f.n}><rect x={xa} y='168' width={xb - xa} height='6' rx='2' fill={col(f.c)}/>"
        "<text x={xm} y='194' textAnchor='middle' fontSize='13' fontWeight='600' fill={ink} {...datum(f, 'w')}>{f.w}</text>"
        "<text x={xm} y='212' textAnchor='middle' fontSize='12.5' fill={ink} {...datum(f, 'v')}>{f.n === 'cmd' ? `${f.b} = "
        + cmd_name + "` : `${f.b} = ${f.v}`}</text>"
        "<text x={xm} y='229' textAnchor='middle' fontSize='11.5' fill={quiet} {...datum(f, 'msb')}>[{f.msb}:{f.lsb}]</text></g>; })}</g>"
        "<text data-claude-text-id='first' x='24' y='252' fontSize='12' fill={quiet}>bit 34 is sent first, bit 0 (cmd LSB) last; frame bit = host_data bit + 3</text>"
        "</svg>; }}</claude.Visualize>;"
    )
    return code


def main():
    ev = json.loads((OUT / "timing_checks.txt").read_text().split("EVENTS: ", 1)[1])
    events = dict(accept=None)
    for name in META:
        m = META[name]
        if name in ("entry", "prog"):
            m["ref"] = ev["prog"]["accept"]
        elif name == "erase":
            m["ref"] = ev["erase"]["accept"]
        elif name == "read":
            m["ref"] = ev["read"]["accept"]
        elif name == "inf_start":
            m["ref"] = ev["inf"]["last_pixel"]
        else:
            m["ref"] = ev["inf"]["compute_done"]
        code = build(name, {})
        (OUT / f"widget_{name}.js").write_text(code)
        print(name, len(code))
    code = build_spi()
    (OUT / "widget_spi.js").write_text(code)
    print("spi", len(code))


if __name__ == "__main__":
    main()
