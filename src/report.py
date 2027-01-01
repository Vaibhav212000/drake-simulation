"""Step 8e: turn result.json into a pass/fail report.   usage: report.py RESULT.json OUT.html"""
import html, json, math, sys

def advice(r):
    i, bad = r["info"], [c for c in r["cases"] if not c["ok"]]; reach = (i["pin_d"] - i["tip_d"]) / 2 + i["gap"]
    if not bad: return "Works, even when the robot is a little off."
    if any("edge" in c["why"] or "chamfer" in c["why"] for c in bad) and r["offset"] > reach: return f"Place the pin within {math.floor(reach * 10) / 10:g} mm, or use a wider chamfer. Now the chamfer and gap can only correct {reach:.2f} mm."
    return "Hold the pin straighter, or make the hole wider."

def fragment(r):
    i = r["info"]; e = html.escape; n = sum(c["ok"] for c in r["cases"]); L = r["limits"]
    rows = "".join(f'<tr><td>{e(c["name"])}</td><td>{"in" if c["ok"] else "<b>stuck</b>, " + e(c["why"])}</td><td class="n">{c["push"]:.1f} N</td></tr>' for c in r["cases"])
    lim = f'<p>It still goes in up to about <b>{L["offset"]:.1f} mm</b> off, or <b>{L["tilt"]:.1f}°</b> tilted.</p>' if L else ""
    return (f'<div><h3>{i["pin_d"]:g} mm pin <span class="v {"pass" if r["passed"] else "fail"}">{"PASS" if r["passed"] else "FAIL"}</span></h3>'
            f'<p>{n} of {len(r["cases"])} tests go in. {advice(r)}</p>{lim}'
            f'<table><thead><tr><th>Test</th><th>Result</th><th style="text-align:right">Highest push</th></tr></thead><tbody>{rows}</tbody></table>'
            f'<p style="font-size:15px">Measured from the CAD files: pin {i["pin_d"]:.2f} mm, hole {i["hole_d"]:.2f} mm, so {i["gap"]:.2f} mm free on each side. Hole {i["depth"]:.2f} mm deep. Chamfer {i["chamfer_h"]:.1f} mm at {i["chamfer_deg"]:.0f}°. Gap left after meshing: {i["gap_in_mesh"]:.4f} mm.</p></div>')

def page(r):
    return ('<!DOCTYPE html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width"><title>Assembly report</title><style>body{font:16px/1.5 Georgia,serif;max-width:700px;margin:30px auto;padding:0 16px}'
            '.v{color:#fff;padding:3px 12px;border-radius:5px}.pass{background:#1f7a3d}.fail{background:#c1121f}table{border-collapse:collapse;width:100%}td,th{border-bottom:1px solid #ccc;padding:6px 0;text-align:left}td.n{text-align:right}</style>'
            f'<h1>Assembly report</h1><p>{html.escape(r["info"]["pin_file"])} into {html.escape(r["info"]["board_file"])}. Allowed error: {r["offset"]:g} mm and {r["tilt"]:g}°. Allowed push: {r["push"]:g} N.</p>' + fragment(r) +
            '<p>Assumed, not in the CAD files: steel, friction 0.6, a 0.3 kg gripper. Pushes are on the high side while the chamfer slides.</p></html>')

if __name__ == "__main__": open(sys.argv[2], "w").write(page(json.load(open(sys.argv[1]))))
