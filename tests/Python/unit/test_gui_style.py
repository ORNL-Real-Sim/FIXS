"""The FIXS window's look rules (gui/style.py): readable in light and dark themes, no
text made smaller than the base font, no fixed grey that disappears on a dark window."""
import os
import re

GUI = os.path.join(os.path.dirname(__file__), "..", "..", "..", "scripts", "cosim", "gui")


def _sources():
    for name in sorted(os.listdir(GUI)):
        if name.endswith(".py"):
            with open(os.path.join(GUI, name), encoding="utf-8") as f:
                yield name, f.read()


def test_no_small_text():
    bad = [(n, m.group(0)) for n, s in _sources() for m in re.finditer(r"<small>|font-size:\s*[0-8]pt", s)]
    assert not bad, f"secondary text is muted by colour (style.note), not shrunk: {bad}"


def test_no_palette_mid_text():
    bad = [n for n, s in _sources() if re.search(r"[^-]color:\s*palette\(mid\)", s)]
    assert not bad, f"palette(mid) text vanishes on a dark window; use style.muted(): {bad}"


def test_no_shrunken_fonts():
    bad = [(n, m.group(0)) for n, s in _sources()
           for m in re.finditer(r"setPointSizeF\([^)]*\*\s*0\.[0-8]\d*\)", s)]
    assert not bad, f"fonts below the base size: {bad}"
