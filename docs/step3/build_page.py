"""Fill page.template.html with the chart and the hand's code."""
import base64, html, pathlib
R = pathlib.Path(__file__).resolve().parents[2]
s = (R / "docs/step3/page.template.html").read_text()
s = s.replace("@@HAND@@", html.escape((R / "src/hand.py").read_text()))
s = s.replace("@@IMG@@", "data:image/png;base64," + base64.b64encode((R / "docs/step3/hand_force.png").read_bytes()).decode())
(R / "docs/step3/index.html").write_text(s)
