"""Fill page.template.html with the picture, two limits and the code."""
import base64, html, json, pathlib
R = pathlib.Path(__file__).resolve().parents[2]
L = {(json.dumps(r["case"]), r["what"]): r["limit"] for i in range(3) for r in json.loads((R / f"results/step7_{i}.json").read_text())}
s = (R / "docs/step7/page.template.html").read_text()
for k, v in {"TN": f"{L['{}', 'tilt']:.1f}", "TG": f"{L[json.dumps({'gap': 0.02}), 'tilt']:.1f}", "SWEEP": html.escape((R / "src/step7_sweep.py").read_text()),
             "IMG": "data:image/png;base64," + base64.b64encode((R / "docs/step7/what_matters.png").read_bytes()).decode()}.items(): s = s.replace(f"@@{k}@@", v)
(R / "docs/step7/index.html").write_text(s)
