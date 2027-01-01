"""Fill page.template.html with the picture, the numbers and the code."""
import base64, html, json, pathlib
R = pathlib.Path(__file__).resolve().parents[2]
n = json.loads((R / "results/step6_theory.json").read_text()); theory, sim = n["chamfer"][2]      # 1 mm off, normal friction
rows = [("15 mm/s, default damping (as in step 4)", n["damped_fast"]), ("2 mm/s, default damping", n["damped_slow"]), ("15 mm/s, no damping", n["undamped_fast"]),
        ("2 mm/s, no damping", sim), ("Theory", theory)]
s = (R / "docs/step6/page.template.html").read_text()
for k, v in {"ROWS": "".join(f"<tr><td>{a}</td><td>{b:.2f} N</td></tr>" for a, b in rows), "FAST": f"{n['damped_fast']:.2f}", "T1": f"{theory:.2f}", "S1": f"{sim:.2f}",
             "WORST": f"{100 * n['worst']:.0f}", "THEORY": html.escape((R / "src/step6_theory.py").read_text()),
             "IMG": "data:image/png;base64," + base64.b64encode((R / "docs/step6/theory_check.png").read_bytes()).decode()}.items(): s = s.replace(f"@@{k}@@", v)
(R / "docs/step6/index.html").write_text(s)
