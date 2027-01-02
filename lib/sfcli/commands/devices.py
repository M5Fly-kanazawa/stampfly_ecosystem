"""
sf devices - Tell the vehicle and the controller apart

Reads the firmware of every Espressif device on USB and shows which one is the
vehicle and which one is the controller. Each device restarts once.

USB につながっている Espressif の機器のファームウェアを読み、どれが機体でどれが送信機かを
表示します。機器はそれぞれ 1 回再起動します。
"""

import argparse
import json
from dataclasses import replace

from ..utils import console, device_identity as identity, espidf, platform, serial_port

COMMAND_NAME = "devices"
COMMAND_HELP = "Show which USB device is the vehicle and which is the controller"
JSON_MARK = "sf-devices:"       # starts the line that holds the JSON / JSON の行の先頭


def register(subparsers: argparse._SubParsersAction) -> None:
    """Register command with CLI / コマンドを登録"""
    parser = subparsers.add_parser(COMMAND_NAME, help=COMMAND_HELP, description=__doc__,
                                   formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("-p", "--port", default=None, help="Look at this port only")
    parser.add_argument("--json", action="store_true", help=f"One line for programs: '{JSON_MARK} [...]'")
    parser.set_defaults(func=run)


def run(args: argparse.Namespace) -> int:
    """Execute devices command / devices コマンドを実行"""
    found = [p for p in identity.connected() if args.port in (None, p.device)]
    if not found and not args.json:
        console.error("No Espressif device on USB" if args.port is None else f"No Espressif device on {args.port}")
        return 1
    idf_path = platform.esp_idf_path()
    env = espidf.prepare_idf_env(idf_path) if idf_path else None
    problem = espidf.verify_idf_env(env) if env else "ESP-IDF not found. Please install ESP-IDF first."
    if problem:
        console.error(problem)
        return 1

    devices = []
    for p in found:
        console.info(f"Reading {p.label()} (it restarts)")
        devices.append(identity.read_device(p.device, p.serial_number or "", env))
    # Restarting may have given them other port names / 再起動でポート名が変わっていることがある
    devices = [replace(d, port=serial_port.port_of(d.serial) or d.port) if d.serial else d for d in devices]
    if args.json:
        print(JSON_MARK, json.dumps([d.as_dict() for d in devices]), flush=True)
        return 0
    for d in devices:
        what = {identity.VEHICLE: "vehicle (機体)", identity.CONTROLLER: "controller (送信機)"}.get(d.role, "unknown (分からない)")
        detail = d.error or (f"{d.firmware.project}, built {d.firmware.built}" + (", factory firmware" if d.factory else "")
                             if d.firmware else "no application inside")
        (console.warning if not d.role else console.success)(f"{d.port}: {what}  serial {d.serial or '-'}  {detail}")
    return 0 if all(d.role for d in devices) else 1
