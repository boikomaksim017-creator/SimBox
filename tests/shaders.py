"""Check the exact GLSL programs used in SimBox before a driver sees them."""
import re
from pathlib import Path
import tempfile
import subprocess

source = (Path(__file__).resolve().parents[1] / "src/graphics.hpp").read_text(encoding="utf-8")
blocks = re.findall(r'R"GL\((.*?)\)GL"', source, re.S)
if len(blocks) != 6:
    raise RuntimeError("Review shader list after adding or removing stages")
# Some drivers accept a scalar overload of GLSL noise3, others reject it.
def conflicts(text):
    return bool(re.search(r'\b(?:float|vec[234])\s+noise[1234]\s*\(', text))

if not conflicts("float noise3(vec3 p) { return p.x; }") or conflicts("float sbStoneHash(vec3 p) { return p.x; }"):
    raise RuntimeError("Broken built-in function name check")
picker = Path(__file__).resolve().parents[1] / "src/visible_selection.hpp"
[selection] = re.findall(r'R"GL\((.*?)\)GL"', picker.read_text(encoding="utf-8"), re.S)
blocks.extend((blocks[0], selection))
glass = picker.with_name("glass_optics.hpp")
vertex, fragment = re.findall(r'R"GL\((.*?)\)GL"', glass.read_text(encoding="utf-8"), re.S)
blocks.extend((vertex, fragment))
with tempfile.TemporaryDirectory() as output:
    for label, vert, frag in zip(("scene", "interface", "sky", "selection", "glass"), blocks[::2], blocks[1::2]):
        paths = []
        for ext, shader in (("vert", vert), ("frag", frag)):
            if conflicts(shader):
                raise RuntimeError(f"{label}.{ext} redefines a GLSL built-in noise function")
            path = Path(output) / (label + "." + ext)
            path.write_text(shader, encoding="utf-8")
            paths.append(path)
        subprocess.run(["glslangValidator", "-l", *paths], check=True)
