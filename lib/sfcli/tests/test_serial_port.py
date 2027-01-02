#!/usr/bin/env python3
"""
test_serial_port.py - which port sf flash / monitor / cal use without -p
test_serial_port.py - -p なしの sf flash / monitor / cal が使うポートの試験

pyserial and the OS port list are replaced by stand-ins, so no device is needed.
pyserial と OS のポート一覧は代役に置き換えるので、機器は要らない。
"""

from __future__ import annotations

import sys
import types
from types import SimpleNamespace
from unittest import mock

from sfcli.utils import serial_port as sp

OTHER = dict(vid=0x10C4, pid=0xEA60, serial_number="0001")


def _esp(mac):
    return dict(vid=0x303A, pid=0x1001, serial_number=mac)


def _resolve(usb, requested=None, tty=False, answer=None, pyserial=True):
    """usb: {device: USB fields, or {} for a port without USB identity}"""
    infos = [SimpleNamespace(device=d, **{**dict(vid=None, pid=None, serial_number=None), **f})
             for d, f in usb.items()]
    tools = types.ModuleType("serial.tools")
    tools.list_ports = SimpleNamespace(comports=lambda: infos)
    mods = {"serial": types.ModuleType("serial") if pyserial else None,
            "serial.tools": tools if pyserial else None}
    ask = mock.Mock(return_value=answer)
    with mock.patch.dict(sys.modules, mods), \
         mock.patch.object(sp.platform, "serial_ports", return_value=list(usb)), \
         mock.patch.object(sys, "stdin", SimpleNamespace(isatty=lambda: tty)), \
         mock.patch("builtins.input", ask):
        return sp.resolve_port(requested, "flash vehicle"), ask


def test_picks_the_only_espressif_device_not_the_first_name():
    usb = {"COM1": {}, "COM3": OTHER, "COM10": _esp("AA")}
    assert _resolve(usb)[0] == "COM10"


def test_two_espressif_devices_are_never_chosen_silently():
    usb = {"/dev/ttyACM0": _esp("AA"), "/dev/ttyACM1": _esp("BB")}
    port, ask = _resolve(usb)
    assert port is None
    ask.assert_not_called()


def test_two_espressif_devices_ask_on_a_terminal():
    usb = {"/dev/ttyACM0": _esp("AA"), "/dev/ttyACM1": _esp("BB")}
    assert _resolve(usb, tty=True, answer="2")[0] == "/dev/ttyACM1"
    for bad in ("", "0", "3", "x"):
        assert _resolve(usb, tty=True, answer=bad)[0] is None


def test_other_devices_are_not_used():
    assert _resolve({"COM1": {}})[0] is None
    assert _resolve({"/dev/ttyUSB0": OTHER})[0] is None
    assert _resolve({})[0] is None


def test_explicit_port_is_used_as_is():
    usb = {"/dev/ttyACM0": _esp("AA"), "/dev/ttyACM1": _esp("BB")}
    assert _resolve(usb, requested="/dev/ttyX")[0] == "/dev/ttyX"


def test_without_pyserial_only_a_single_port_is_used():
    assert _resolve({"COM5": {}}, pyserial=False)[0] == "COM5"
    assert _resolve({"COM5": {}, "COM6": {}}, pyserial=False)[0] is None


def test_windows_ports_are_in_numeric_order():
    values = ["COM10", "COM3", "COM1"]

    def enum_value(_key, i):
        if i >= len(values):
            raise OSError
        return ("", values[i], 1)

    winreg = SimpleNamespace(HKEY_LOCAL_MACHINE=0, OpenKey=lambda *a: 0, EnumValue=enum_value)
    with mock.patch.dict(sys.modules, {"winreg": winreg}), \
         mock.patch.object(sp.platform, "is_windows", return_value=True):
        assert sp.platform.serial_ports() == ["COM1", "COM3", "COM10"]
