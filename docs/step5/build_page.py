"""Fill page.template.html with the picture, the limits and the code."""
import base64, html, json, pathlib
R = pathlib.Path(__file__).resolve().parents[2]
L = {json.dumps(r["case"]): r["limit_mm"] for r in json.loads((R / "results/step5_limits.json").read_text())}
rows = [("None (normal)", {}), ("Softer steel, 1e10 Pa", {"modulus": "1e10"}), ("Harder steel, 1e12 Pa", {"modulus": "1e12"}), ("Friction 0.3 instead of 0.6", {"friction": 0.3}),
        ("Friction 0.1", {"friction": 0.1}), ("Time step 0.25 ms instead of 0.5 ms", {"dt": 0.00025}), ("Point contact", {"contact": "point"})]
s = (R / "docs/step5/page.template.html").read_text()
s = s.replace("@@ROWS@@", "".join(f"<tr><td>{n}</td><td>{L[json.dumps(c)]:.2f} mm</td></tr>" for n, c in rows)).replace("@@NORMAL@@", f"{L['{}']:.2f}")
s = s.replace("@@SWEEP@@", html.escape((R / "src/step5_sweep.py").read_text()))
s = s.replace("@@IMG@@", "data:image/png;base64," + base64.b64encode((R / "docs/step5/limits.png").read_bytes()).decode())
(R / "docs/step5/index.html").write_text(s)
