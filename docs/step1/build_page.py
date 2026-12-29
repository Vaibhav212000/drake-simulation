"""Fill page.template.html with the measured data, the code and the 3D screenshot."""
import base64, html, json, pathlib
R = pathlib.Path(__file__).resolve().parents[2]
g = lambda n: [r for r in json.load(open(R / f"results/steel_{n}.json")) if 1.5005 < r[0] < 1.6005]
p, h = g("point_1ms"), g("hydro_nomargin"); assert len(p) == len(h) == 100
e = lambda f: html.escape((R / f).read_text())
s = (R / "docs/step1/page.template.html").read_text()
for k, v in {"@@P@@": json.dumps([[round(r[1], 3), round(r[2], 2), round(r[3], 2)] for r in p]),
             "@@H@@": json.dumps([round(r[1], 3) for r in h]), "@@PY@@": e("src/step1_peg_on_plate.py"),
             "@@PARTS@@": e("src/make_parts.py"), "@@PEG@@": e("models/peg.sdf"), "@@PLATE@@": e("models/plate.sdf"),
             "@@IMG@@": "data:image/png;base64," + base64.b64encode((R / "docs/step1/meshcat.png").read_bytes()).decode()}.items():
    s = s.replace(k, v)
(R / "docs/step1/index.html").write_text(s)
