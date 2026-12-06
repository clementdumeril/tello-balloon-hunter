"""Put the Graphviz renderings (media/<name>.svg) inline in index.html, where <!--SVG:name--> stands, so they use
the page's Computer Modern font. Run again after re-rendering: it replaces what is between the two markers.

    dot -Tsvg -Gfontname=Times -Nfontname=Times -Efontname=Times -Nfontsize=14 -Efontsize=12 -Gbgcolor=transparent ros_graph.dot -o ros_graph.svg
    (tf_tree: -Nfontsize=13 -Efontsize=11)
"""
import re

from tbh_style import MEDIA, SITE

LABEL = {"ros_graph": "ROS 2 node and topic graph of real.launch.py", "tf_tree": "TF tree of the map frame"}

page = SITE / "index.html"
html = page.read_text(encoding="utf-8")
for name, label in LABEL.items():
    svg = (MEDIA / f"{name}.svg").read_text(encoding="utf-8")
    svg = svg[svg.index("<svg"):]
    svg = re.sub(r"<!--.*?-->\s*", "", svg, flags=re.S)
    svg = re.sub(r'<svg width="[^"]*" height="[^"]*"', f'<svg role="img" aria-label="{label}"', svg, count=1)
    block = f"<!--SVG:{name}-->\n{svg.strip()}\n<!--/SVG:{name}-->"
    pat = re.compile(rf"<!--SVG:{name}-->(.*?<!--/SVG:{name}-->)?", re.S)
    html, n = pat.subn(lambda m: block, html, count=1)
    print(name, "inlined" if n else "marker not found")
page.write_text(html, encoding="utf-8")
