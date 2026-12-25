"""The shared look of the pages: written in, asking the network for nothing, touching no colour with a meaning."""
from __future__ import annotations

import os
import re

import pytest

import dirtlathe
from dirtlathe import remote, ui
from dirtlathe.brand import MARK, styled

PAGES = ("ui.html", "monitor.html", "guide.html")
# The colours a person on a site acts on. A change here is a safety change: it needs a reason of its own.
STATUS = {"good": "#0aac23", "warning": "#fbb315", "serious": "#f18a59", "critical": "#dc3c3d"}
GROUND = {"high": ("#ec4647", "#eb6263"), "low": ("#257de0", "#338ced"), "neutral": ("#efefef", "#383838"),
          "machine": ("#191919", "#efefef")}


def raw(name):
    """One of the package's own files, as text."""
    with open(os.path.join(os.path.dirname(dirtlathe.__file__), name), encoding="utf-8") as f:
        return f.read()


def values(css, name):
    """Every value a CSS variable is given, in order: light first, then dark."""
    return re.findall(rf"--{name}:\s*(#[0-9a-fA-F]+)", css)


def contrast(a, b):
    """The WCAG contrast ratio of two colours."""
    def lum(c):
        v = [int(c[i:i + 2], 16) / 255 for i in (1, 3, 5)]
        r, g, b = (x / 12.92 if x <= 0.04045 else ((x + 0.055) / 1.055) ** 2.4 for x in v)
        return 0.2126 * r + 0.7152 * g + 0.0722 * b
    lo, hi = sorted((lum(a), lum(b)))
    return (hi + 0.05) / (lo + 0.05)


@pytest.mark.parametrize("name", PAGES)
def test_a_page_carries_the_look_and_loads_nothing(name):
    """The style and its font are in the page itself, before the page's own colours, which have the last word."""
    html = styled(raw(name))
    assert MARK not in html and "__FONT__" not in html and "data:font/woff2;base64,d09GMg" in html
    assert not re.findall(r"url\((?![\"']?data:)", html)
    assert html.index("--surface-0:") < html.index("--critical:")
    assert "font-src 'self' data:" in ui.CSP


def test_the_look_sets_no_colour_with_a_meaning():
    """The shared style names none of them, and each page keeps the values it had."""
    brand = raw("brand.css")
    for var in (*STATUS, *GROUND):
        assert not values(brand, var)
    for name in PAGES:
        for var, want in STATUS.items():
            assert set(values(raw(name), var)) <= {want}
    for name in ("monitor.html", "guide.html"):
        for var, want in GROUND.items():
            assert tuple(values(raw(name), var)) == want


def test_text_reads_and_status_stands_out_as_before():
    """Text passes WCAG AA (4.5) on both surfaces, light and dark; status colours stand out from the new surfaces at
    least as much as from the greys before them (within 1 %)."""
    brand = raw("brand.css")
    before = {"surface-0": ("#f6f6f4", "#111111"), "surface-1": ("#ffffff", "#191919")}
    for surface, old in before.items():
        for k, new in enumerate(values(brand, surface)):
            for text in ("text-primary", "text-secondary"):
                assert contrast(values(brand, text)[k], new) >= 4.5
            for c in STATUS.values():
                assert contrast(c, new) >= 0.99 * contrast(c, old[k])
    for k in (0, 1):
        assert contrast(values(brand, "accent-text")[k], values(brand, "accent")[k]) >= 4.5


def test_mustard_is_only_the_idle_picture():
    """Close to the warning colour, so it is used in one rule only, and that one needs the page to be idle."""
    assert "var(--sun)" not in raw("monitor.html") + raw("guide.html") + raw("brand.css") + remote.PAIR_PAGE
    page = raw("ui.html")
    rule = re.search(r"body\.idle \.sun \{[^}]*\}", page)
    assert rule and rule.group(0).count("var(--sun)") == page.count("var(--sun)") == 2
    assert 'classList.toggle("idle", !run' in page and 'classList.remove("idle")' in page
