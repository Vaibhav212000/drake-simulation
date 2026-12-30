"""Fill page.template.html with the picture and the code."""
import base64, html, pathlib
R = pathlib.Path(__file__).resolve().parents[2]
s = (R / "docs/step4/page.template.html").read_text()
s = s.replace("@@INSERT@@", html.escape((R / "src/insert.py").read_text()))
s = s.replace("@@IMG@@", "data:image/png;base64," + base64.b64encode((R / "docs/step4/hole_three_cases.png").read_bytes()).decode())
(R / "docs/step4/index.html").write_text(s)
