"""
Which connected device is the vehicle and which is the controller
つながっている機器の、どれが機体でどれが送信機か

Over USB both look the same. What differs is the firmware inside: every ESP-IDF
application carries a description with its project name, build time and a hash.
This module reads that description, from a device (with esptool) or from a .bin.
Reading restarts the device, so it happens only when asked for.

USB で見えるものは、どちらも同じである。違うのは中のファームウェアで、ESP-IDF の
アプリは、プロジェクト名、ビルドの日時、ハッシュを書いた説明を必ず持つ。このモジュールは
その説明を、機器（esptool を使う）か .bin から読む。読むと機器が再起動するので、頼まれた
ときだけ行う。
"""

import struct
import subprocess
import sys
import tempfile
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import List, Optional

from . import serial_port
from .paths import paths

APP_ADDRESS = 0x10000       # of the application, in every StampFly partition table / アプリの位置。どのパーティション表でも同じ
DESC_OFFSET = 0x20          # after the image header and the first segment header / イメージとセグメントの見出しの後
DESC_SIZE = 256             # sizeof(esp_app_desc_t)
DESC_MAGIC = 0xABCD5432     # ESP_APP_DESC_MAGIC_WORD
READ_TIMEOUT_S = 40

VEHICLE, CONTROLLER = "vehicle", "controller"
# project() names in firmware/*/CMakeLists.txt / firmware/*/CMakeLists.txt の project() の名前
ROLES = {"stampfly_vehicle": VEHICLE, "stampfly_workshop": VEHICLE, "firmware_controller": CONTROLLER}
FACTORY = {VEHICLE: "StampFlyVehicle_V1.0.0_merged_0x0.bin", CONTROLLER: "StampFlyController_V1.0.0_merged_0x0.bin"}


@dataclass(frozen=True)
class Firmware:
    """What an application says about itself / アプリが自分について書いていること"""
    project: str
    built: str
    sha: str        # of the ELF file; names one build exactly / ELF のハッシュ。ビルド 1 回を特定する


@dataclass(frozen=True)
class Device:
    port: str
    serial: str = ""
    role: str = ""          # vehicle, controller, or "" when the firmware does not tell / 中身から分からなければ空
    factory: bool = False   # the firmware it was sold with / 出荷時のファームウェア
    firmware: Optional[Firmware] = None
    error: str = ""

    def as_dict(self) -> dict:
        return asdict(self)


def parse(desc: bytes) -> Optional[Firmware]:
    """Read an esp_app_desc_t; None when it is not one (erased flash, for example)
    esp_app_desc_t を読む。そうでなければ None（消去されたフラッシュなど）"""
    if len(desc) < 176 or struct.unpack_from("<I", desc)[0] != DESC_MAGIC:
        return None

    def text(at: int, size: int) -> str:
        return desc[at:at + size].split(b"\0")[0].decode("ascii", "replace")
    return Firmware(project=text(48, 32), built=f"{text(96, 16)} {text(80, 16)}".strip(), sha=desc[144:176].hex())


def read_image(path: Path, app_at: int = 0) -> Optional[Firmware]:
    """From a .bin file; app_at is where the application starts in it
    .bin ファイルから読む。app_at は、その中でアプリが始まる位置"""
    try:
        with open(path, "rb") as f:
            f.seek(app_at + DESC_OFFSET)
            return parse(f.read(DESC_SIZE))
    except OSError:
        return None


def role_of(firmware: Optional[Firmware]) -> tuple:
    """(role, whether it is the factory firmware) / (役割, 出荷時のものか)"""
    if firmware is None:
        return "", False
    for role, name in FACTORY.items():      # both were built with Arduino and share one project name / どちらも Arduino 製で、プロジェクト名が同じ
        original = read_image(paths.firmware() / "legacy" / name, APP_ADDRESS)
        if original and original.sha == firmware.sha:
            return role, True
    return ROLES.get(firmware.project, ""), False


def read_device(port: str, serial: str = "", env: Optional[dict] = None) -> Device:
    """Ask the device itself. It restarts afterwards.
    機器そのものに聞く。その後、機器は再起動する。"""
    with tempfile.TemporaryDirectory() as folder:
        out = Path(folder) / "desc.bin"
        # sys.executable and watchdog_reset: see commands/flash.py / 理由は commands/flash.py を参照
        cmd = [sys.executable, "-m", "esptool", "--chip", "esp32s3", "-p", port, "--before", "default_reset", "--after", "watchdog_reset",
               "read_flash", hex(APP_ADDRESS + DESC_OFFSET), str(DESC_SIZE), str(out)]
        try:
            r = subprocess.run(cmd, env=env, capture_output=True, text=True, errors="replace", timeout=READ_TIMEOUT_S)
        except subprocess.TimeoutExpired:
            return Device(port, serial, error="no answer")
        if r.returncode != 0 or not out.exists():
            said = [x.strip() for x in (r.stdout + "\n" + r.stderr).splitlines() if x.strip()]
            return Device(port, serial, error=next((x for x in said if "rror" in x), said[-1] if said else "esptool failed"))
        firmware = parse(out.read_bytes())
    role, factory = role_of(firmware)
    return Device(port, serial, role, factory, firmware)


def connected() -> List[serial_port.SerialPort]:
    """Espressif devices on USB, without touching them
    USB にある Espressif の機器。機器には触らない"""
    return [p for p in serial_port.list_serial_ports() if p.is_espressif]
