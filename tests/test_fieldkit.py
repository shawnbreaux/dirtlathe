"""What a first field test needs before anything is wired: the files, the installation, and two computers that agree."""
from __future__ import annotations

import os
import re
import types

import pytest

from dirtlathe import __version__, fieldkit, wire
from dirtlathe.cli import load, main

ROOT = os.path.join(os.path.dirname(__file__), "..")


def test_the_field_kit_is_written_and_is_the_repositorys_own(tmp_path):
    """`dirtlathe fieldkit DIR` writes the program, the settings files and the watchdog script. They are the files
    of examples/field and dirtlathe/, byte for byte: installed with pip, a person had none of them. Files that are
    already there are not written over unasked."""
    main(["fieldkit", str(tmp_path / "kit")])
    got = sorted(os.listdir(tmp_path / "kit"))
    assert got == ["first_drive.dirt", "kill_watchdog.lua", "loader.param", "loader_pixhawk6c.param",
                   "loader_um982.param"]
    for name in fieldkit.FILES:
        with open(tmp_path / "kit" / name, "rb") as a, open(os.path.join(ROOT, "examples", "field", name), "rb") as b:
            assert a.read() == b.read(), name
    script = os.path.join(ROOT, "dirtlathe", "kill_watchdog.lua")
    with open(tmp_path / "kit" / "kill_watchdog.lua", "rb") as a, open(script, "rb") as b:
        assert a.read() == b.read()
    (tmp_path / "kit" / "first_drive.dirt").write_text("changed to fit the field")
    with pytest.raises(SystemExit):
        main(["fieldkit", str(tmp_path / "kit")])
    assert (tmp_path / "kit" / "first_drive.dirt").read_text() == "changed to fit the field"
    main(["fieldkit", str(tmp_path / "kit"), "--overwrite"])
    assert "site first_drive" in (tmp_path / "kit" / "first_drive.dirt").read_text()
    assert load(str(tmp_path / "kit" / "first_drive.dirt")).site["name"] == "first_drive"


def test_the_two_settings_files_differ_only_in_the_receiver():
    """The file for a receiver with two antennas is the other one with its last part changed: the levers, the relay,
    the watchdog and the radio failsafe are set alike, and only it names a heading source."""
    def settings(name: str) -> dict[str, str]:
        with open(os.path.join(ROOT, "examples", "field", name), encoding="utf-8") as f:
            return dict(ln.strip().split(",") for ln in f if ln.strip() and not ln.startswith("#"))
    one, two = settings("loader.param"), settings("loader_um982.param")
    alike = {k: v for k, v in one.items() if k != "GPS1_TYPE"}
    assert {k: v for k, v in two.items() if k in alike} == alike
    assert one["GPS1_TYPE"] == "24" and two["GPS1_TYPE"] == "25" and two["EK3_SRC1_YAW"] == "2"
    assert "EK3_SRC1_YAW" not in one and two["GPS1_MB_TYPE"] == "1" and two["SERIAL3_BAUD"] == "230"


def test_the_pixhawk_file_differs_only_in_what_the_board_changes():
    """The file for a Holybro Pixhawk 6C is the two-antenna one with the board's own settings: the relay on the first
    FMU output (pin 50, output 9 set free for it), no safety switch to wait for, and the second USB port as MAVLink 2.
    The levers, the watchdog, the failsafe, the receiver and the antenna offsets are set alike, and the relay still
    comes up off and not inverted: the bridge does not start otherwise."""
    def settings(name: str) -> dict[str, str]:
        with open(os.path.join(ROOT, "examples", "field", name), encoding="utf-8") as f:
            return dict(ln.strip().split(",") for ln in f if ln.strip() and not ln.startswith("#"))
    matek, pix = settings("loader_um982.param"), settings("loader_pixhawk6c.param")
    board = {"SERVO11_FUNCTION", "RELAY1_PIN"}
    assert {k: v for k, v in pix.items() if k in matek and k not in board} == \
        {k: v for k, v in matek.items() if k not in board}
    assert {k: v for k, v in pix.items() if k not in matek or k in board} == {
        "SERVO9_FUNCTION": "-1", "RELAY1_PIN": "50", "BRD_SAFETY_DEFLT": "0", "SERIAL7_PROTOCOL": "2"}
    assert "SERVO11_FUNCTION" not in pix
    assert pix["RELAY1_FUNCTION"] == "1" and pix["RELAY1_DEFAULT"] == "0" and pix["RELAY1_INVERTED"] == "0"


def test_the_installation_for_a_machine_brings_the_serial_library():
    """`pip install dirtlathe[mavlink]` is what the setup guide says. pymavlink opens /dev/ttyACM0 with pyserial and
    does not ask for it: the first command on the machine's computer ended in "No module named 'serial'"."""
    with open(os.path.join(ROOT, "pyproject.toml"), encoding="utf-8") as f:
        text = f.read()                                   # read as text: Python 3.10 has no TOML reader of its own
    assert re.search(r'^mavlink = \[.*"pyserial>=', text, re.MULTILINE)
    assert '"dirtlathe.fieldkit"' in text
    assert re.search(r'^version = "(.+)"$', text, re.MULTILINE).group(1) == __version__


def test_a_missing_serial_library_is_said_in_words():
    """Without pyserial a serial port gave a traceback. It gives one line that says what to install."""
    from dirtlathe.runtime.stoptime import open_link

    def no_serial(url, **kw):
        """As pymavlink does without pyserial."""
        raise ModuleNotFoundError("No module named 'serial'", name="serial")
    with pytest.raises(ValueError, match="needs pyserial: pip install pyserial"):
        open_link(types.SimpleNamespace(mavlink_connection=no_serial), "/dev/ttyACM0")
    with pytest.raises(ModuleNotFoundError):                          # any other missing module is not hidden
        open_link(types.SimpleNamespace(mavlink_connection=lambda url, **kw: (_ for _ in ()).throw(
            ModuleNotFoundError("No module named 'x'", name="x"))), "/dev/ttyACM0")


def test_the_version_is_printed(capsys):
    """`dirtlathe --version`: there was no way to ask which one is installed."""
    with pytest.raises(SystemExit) as e:
        main(["--version"])
    assert e.value.code == 0 and capsys.readouterr().out.strip() == f"dirtlathe {__version__}"


def test_a_heartbeat_names_its_version_and_its_program():
    """A sender says which dirtlathe it is and which copy of the program it has; one that says neither is read as
    saying neither."""
    name = wire.new_sender("9f8e7d6c")
    assert len(name) <= 64 and wire.sender_says(name) == (__version__, "9f8e7d6c")
    assert wire.sender_says(wire.new_sender()) == (__version__, None)
    assert wire.sender_says("1a2b3c4d") == (None, None) and wire.sender_says("") == (None, None)
    assert wire.new_sender("x") != wire.new_sender("x")                # and each run has a name of its own


def test_a_bridge_does_not_start_on_an_open_broker_across_a_network(tmp_path, capsys):
    """An open broker lets anybody on its network say "resume". On this computer alone that is the bench; on another
    computer the bridge is not started unless that is asked for outright. Nothing is connected to before that."""
    fieldkit.write(str(tmp_path))
    argv = ["mavlink", str(tmp_path / "first_drive.dirt"), "--machine", "loader", "--vehicle", "udpin:127.0.0.1:1",
            "--origin", "34.0,-85.0", "--kill-relay", "0"]
    with pytest.raises(SystemExit) as e:
        main([*argv, "--broker", "mqtt://10.11.12.13"])
    assert e.value.code == 1
    assert "the broker at 10.11.12.13 is open" in capsys.readouterr().err
