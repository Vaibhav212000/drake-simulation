"""Fill page.template.html with the two NIST results."""
import json, pathlib, sys
H = pathlib.Path(__file__).resolve().parent; R = H.parents[1]; sys.path.insert(0, str(R / "src")); from report import fragment
A = [json.load(open(R / f"results/{n}/result.json")) for n in ("nist16", "nist8")]
D = [dict(d=r["info"]["pin_d"], tip=round(r["info"]["tip_d"], 3), ch=round(r["info"]["chamfer_h"], 3), L=r["info"]["length"], hole=round(r["info"]["hole_d"], 3), depth=round(r["info"]["depth"], 3),
          cases=[dict(name=c["name"], ok=c["ok"], why=c["why"], rows=[[round(v, 3 if 0 < j < 4 else 4) for j, v in enumerate(q)][1:8] for q in c["curve"]]) for c in r["cases"]]) for r in A]
s = (H / "page.template.html").read_text(); T = json.load(open(H / "text.json"))
for k, v in {"@@TITLE@@": T["title"], "@@LEAD@@": T["lead"], "@@THEORY@@": T["theory"], "@@OPTS@@": "".join(f'<option value="{i}">{r["info"]["pin_d"]:g} mm pin: {"pass" if r["passed"] else "fail"}</option>' for i, r in enumerate(A)),
             "@@REPORTS@@": "".join(map(fragment, A)), "@@DATA@@": json.dumps(D, separators=(",", ":"))}.items(): s = s.replace(k, v)
(H / "index.html").write_text(s)
