"""Fill page.template.html with the logged forces, the code and the first attempt's picture."""
import base64, csv, html, json, pathlib
R = pathlib.Path(__file__).resolve().parents[2]
f = lambda m: [round(float(r["force_N"]), 3) for r in csv.DictReader(open(R / f"results/step2_{m}.csv"))]
p, h = f("point"), f("hydroelastic"); assert len(p) == len(h) == 5000
s = (R / "docs/step2/page.template.html").read_text()
for k, v in {"@@P@@": json.dumps(p, separators=(",", ":")), "@@H@@": json.dumps(h, separators=(",", ":")),
             "@@LOG@@": html.escape((R / "src/step2_force_log.py").read_text()), "@@PLOT@@": html.escape((R / "src/step2_plot.py").read_text()),
             "@@IMG@@": "data:image/png;base64," + base64.b64encode((R / "docs/step2/attempts/attempt1.png").read_bytes()).decode()}.items():
    s = s.replace(k, v)
(R / "docs/step2/index.html").write_text(s)
