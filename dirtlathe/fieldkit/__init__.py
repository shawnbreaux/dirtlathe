"""The files a first field test starts from, kept in the package so that `pip install` brings them.

`dirtlathe fieldkit DIR` writes them out: the program for a first drive, the autopilot's settings for each kind of
receiver and board, and the engine kill watchdog script for the autopilot's SD card. They are the same files as in the
repository's `examples/field/` (a test holds the two to each other); docs/FIELD_SETUP.md says what to do with them.
"""
from __future__ import annotations

import os
import shutil
from importlib import resources

FILES = ("first_drive.dirt", "loader.param", "loader_um982.param", "loader_pixhawk6c.param")
SCRIPT = "kill_watchdog.lua"


def write(folder: str, overwrite: bool = False) -> list[str]:
    """Write the kit into `folder` (made if it is not there) and return the paths written.

    A file that is already there is left alone and ValueError is raised, unless `overwrite`: the program in it may
    have been changed to fit the field, and the settings to fit the machine.
    """
    os.makedirs(folder, exist_ok=True)
    kit = [(resources.files("dirtlathe.fieldkit") / n, n) for n in FILES]
    kit.append((resources.files("dirtlathe") / SCRIPT, SCRIPT))
    there = [n for _, n in kit if os.path.exists(os.path.join(folder, n))]
    if there and not overwrite:
        raise ValueError(f"already in {folder}: {', '.join(there)} (give --overwrite to replace them)")
    out = []
    for src, name in kit:
        with resources.as_file(src) as path:
            shutil.copyfile(path, os.path.join(folder, name))
        out.append(os.path.join(folder, name))
    return out
