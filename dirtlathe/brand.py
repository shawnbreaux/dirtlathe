"""The look the console, the live map and the operator's guide share: `brand.css` and the heading font, written into
each page. A page stays one file that asks the network for nothing, and a replay opens anywhere.

The font is Fraunces, bold and soft, cut down to the Latin letters (SIL Open Font License, `heading.OFL.txt`).
"""
from __future__ import annotations

import base64
import functools
import os

HERE = os.path.dirname(__file__)
MARK = "/*DIRTLATHE_BRAND*/"      # where a page wants the shared style: before its own, which then has the last word


@functools.cache
def _css() -> str:
    """The shared style with the font in it. Read once: a page asked for later needs nothing from the disk for it."""
    with open(os.path.join(HERE, "heading.woff2"), "rb") as f:
        font = base64.b64encode(f.read()).decode("ascii")
    with open(os.path.join(HERE, "brand.css"), encoding="utf-8") as f:
        return f.read().replace("__FONT__", font)


def styled(html: str) -> str:
    """The page with the shared style written in at its marker."""
    return html.replace(MARK, _css(), 1)
