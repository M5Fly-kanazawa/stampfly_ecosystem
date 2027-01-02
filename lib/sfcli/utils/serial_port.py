"""
Serial port selection for flash, monitor and calibration commands
書き込み・モニタ・キャリブレーションで使うシリアルポートの選択

The vehicle and the controller both appear as an Espressif USB device
(VID 303a), so the port name alone cannot tell them apart. This module
picks a port by itself only when there is exactly one such device, and
asks the user (or stops) otherwise.

機体と送信機はどちらも Espressif の USB 機器（VID 303a）として見えるため、
ポート名だけでは見分けられない。このモジュールは、該当する機器が 1 台だけの
ときに限って自動で選び、それ以外は利用者に尋ねる（または止まる）。
"""

import sys
import time
from dataclasses import dataclass
from typing import List, Optional

from .console import console
from .platform import platform

ESPRESSIF_USB_VID = 0x303A


@dataclass(frozen=True)
class SerialPort:
    """A serial port and what the OS says about the device behind it
    シリアルポートと、その先の機器について OS が知っていること"""

    device: str
    vid: Optional[int] = None
    pid: Optional[int] = None
    serial_number: Optional[str] = None

    @property
    def is_espressif(self) -> bool:
        return self.vid == ESPRESSIF_USB_VID

    def label(self) -> str:
        """One line for lists / 一覧に出す 1 行"""
        if self.vid is None:
            return self.device
        text = f"{self.device}  USB {self.vid:04x}:{self.pid or 0:04x}"
        if self.is_espressif:
            text += " Espressif"
        # On ESP32-S3 the USB serial number is the MAC address of the board,
        # the only thing that differs between the vehicle and the controller.
        # ESP32-S3 の USB シリアル番号は基板の MAC アドレスで、機体と送信機の
        # 間で違うのはこれだけである。
        if self.serial_number:
            text += f"  serial {self.serial_number}"
        return text


def _usb_info() -> Optional[dict]:
    """Device name -> pyserial port info, or None without pyserial
    デバイス名 → pyserial のポート情報。pyserial が無ければ None"""
    try:
        from serial.tools import list_ports
    except ImportError:
        return None
    return {p.device: p for p in list_ports.comports()}


def list_serial_ports() -> List[SerialPort]:
    """List serial ports with their USB identity
    シリアルポートを USB の識別情報つきで列挙する"""
    info = _usb_info() or {}
    ports = []
    for device in platform.serial_ports():
        p = info.get(device)
        ports.append(SerialPort(
            device=device,
            vid=getattr(p, "vid", None),
            pid=getattr(p, "pid", None),
            serial_number=getattr(p, "serial_number", None),
        ))
    return ports


def port_of(serial_number: str, wait_s: float = 10.0) -> Optional[str]:
    """The port where this very device is now, or None.

    A device that restarts leaves USB for a moment and may return under another
    name (on Linux the lowest free ttyACM number), so wait for it and go by its
    serial number, never by the name it had before.

    その機器そのものが今いるポート。いなければ None。再起動した機器は USB から一瞬消え、別の
    名前で戻ることがある（Linux では空いている一番小さい ttyACM）。だから戻るのを待ち、前の
    名前ではなくシリアル番号で探す。"""
    end = time.monotonic() + wait_s
    while True:
        try:
            ports = list_serial_ports()
        except Exception:       # listing can fail while a device vanishes / 機器が消える瞬間は、一覧を取れないことがある
            ports = []
        for p in ports:
            if p.is_espressif and serial_number and p.serial_number == serial_number:
                return p.device
        if time.monotonic() >= end:
            return None
        time.sleep(0.25)


def resolve_port(requested: Optional[str], purpose: str) -> Optional[str]:
    """Return the port to use, or None after telling the user why not.

    requested: value of -p/--port; used as is when given.
    purpose:   what the port is for, shown when the user has to choose
               (e.g. "flash vehicle").

    使うポートを返す。決められないときは理由を表示して None を返す。
    requested は -p/--port の値で、指定があればそのまま使う。
    purpose は用途（例 "flash vehicle"）で、選んでもらうときに表示する。
    """
    if requested:
        return requested

    ports = list_serial_ports()
    if not ports:
        console.error("No serial port detected. Connect the device, or specify one with -p/--port")
        return None

    espressif = [p for p in ports if p.is_espressif]
    if len(espressif) == 1:
        console.info(f"Auto-detected port: {espressif[0].label()}")
        return espressif[0].device
    if espressif:
        return _choose(espressif, purpose)

    # No Espressif device. Without pyserial nothing can be identified; a
    # single port is then the best guess, as before.
    # Espressif の機器が無い。pyserial が無いと何も識別できないので、その場合に
    # 限り、従来どおり 1 つだけのポートを使う。
    if len(ports) == 1 and _usb_info() is None:
        console.warning(f"Using the only port, {ports[0].device}, without checking what it is "
                        "(pyserial not installed)")
        return ports[0].device

    console.error("No Espressif USB device (303a) found. If one of these is the right port, "
                  "specify it with -p/--port")
    _print_ports(ports)
    return None


def _print_ports(ports: List[SerialPort]) -> None:
    for i, p in enumerate(ports, 1):
        console.print(f"  {i}) {p.label()}")


def _choose(ports: List[SerialPort], purpose: str) -> Optional[str]:
    """Let the user choose among several Espressif devices
    複数の Espressif 機器から利用者に選んでもらう"""
    console.warning(f"{len(ports)} Espressif devices are connected "
                    "(the vehicle and the controller look the same over USB):")
    _print_ports(ports)
    if not (sys.stdin and sys.stdin.isatty()):
        console.error("Unplug the other device, or specify the port with -p/--port")
        return None

    console.print("  Not sure? Press Enter to cancel, unplug the other device, and try again.")
    try:
        answer = input(f"Port to {purpose} [1-{len(ports)}]: ").strip()
    except (EOFError, KeyboardInterrupt):
        answer = ""
        console.print()
    if answer.isdigit() and 1 <= int(answer) <= len(ports):
        return ports[int(answer) - 1].device
    console.error("No port chosen")
    return None
