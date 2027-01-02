"""
The real vehicle on the page: which device it is, what is inside, flashing, Wi-Fi
画面の中の実機: どの機器が機体か、中に何が入っているか、書き込み、Wi-Fi

The page never flies the vehicle. Flashing goes through `sf flash`, and only to a
device whose firmware was just read and is not that of the controller.

この画面は機体を飛ばさない。書き込みは `sf flash` で行い、相手は、直前に中身を読んで、
送信機のものではないと確かめた機器に限る。
"""

import json
import socket
import sys
import threading
import time
from pathlib import Path
from typing import List, Optional

from ..commands.devices import JSON_MARK
from ..commands.flash import WRITE_MARK
from ..utils import device_identity as identity, serial_port
from ..utils.paths import paths
from . import workspace
from .experiment import ExperimentError

AP_ADDRESS = "192.168.10.1"     # of the vehicle on its own Wi-Fi / 機体が自分の Wi-Fi で使うアドレス
LISTEN_S = 3.0
WRITE_LIMIT_S = 300             # writing takes well under a minute / 書き込みは 1 分もかからない
STATES = ("INIT", "IDLE_GROUND", "IDLE_HELD", "ARMED_GROUND", "TAKEOFF", "FLYING", "LANDING", "FLIP")   # flight_state.hpp


class Vehicles:
    """Devices on USB, with what is known about each from earlier looks. Kept in a
    file by USB serial number (the MAC address), on this PC only.
    USB の機器と、前に調べて分かっていること。USB のシリアル番号（MAC アドレス）ごとに、
    この PC のファイルにだけ残す。"""

    def __init__(self, store: Path):
        self._store = store
        self._lock = threading.Lock()
        try:
            known = json.loads(store.read_text(encoding="utf-8"))
            self._known = known if isinstance(known, dict) and all(isinstance(v, dict) for v in known.values()) else {}
        except (OSError, ValueError):
            self._known = {}
        self.devices: List[dict] = []

    def refresh(self) -> bool:
        """See what is plugged in, without touching it. True when something changed.
        何がつながっているかを、機器に触らずに見る。変わったら True。"""
        try:
            ports = identity.connected()
        except Exception:       # listing can fail while a device vanishes / 機器が消える瞬間は、一覧を取れないことがある
            return False
        with self._lock:
            # Without a serial number another device may come to that port: forget it once it is gone
            # シリアル番号がなければ、次は別の機器がそのポートに来うる。外れたら忘れる
            here = {self._key(p.device, p.serial_number) for p in ports}
            self._known = {k: v for k, v in self._known.items() if not k.startswith("port ") or k in here}
            new = [{"port": p.device, "serial": p.serial_number or "", "looked": False, "role": "", "told": "", "factory": False, "firmware": None, "flashed": None,
                    "error": "", **self._known.get(self._key(p.device, p.serial_number), {})} for p in ports]
            changed, self.devices = new != self.devices, new
            return changed

    @staticmethod
    def _key(port: str, serial: Optional[str]) -> str:
        return serial or f"port {port}"

    def learn(self, port: str, serial: str, **facts) -> None:
        with self._lock:
            key = self._key(port, serial)
            self._known[key] = {**self._known.get(key, {}), **facts}
            kept = {k: v for k, v in self._known.items() if not k.startswith("port ")}
            try:
                self._store.parent.mkdir(parents=True, exist_ok=True)
                self._store.write_text(json.dumps(kept, ensure_ascii=False, indent=1), encoding="utf-8")
            except OSError:
                pass            # only a convenience is lost / 便利さが減るだけ
        self.refresh()

    def read(self, found: dict) -> None:
        """Take in what `sf devices` said about one device
        `sf devices` が 1 台について言ったことを取り込む"""
        facts = {k: found[k] for k in ("role", "factory", "firmware", "error")}
        known = self._known.get(self._key(found["port"], found["serial"]), {})
        if found["error"]:
            facts = {"error": found["error"]}
        else:
            if (known.get("flashed") or {}).get("sha") != (found["firmware"] or {}).get("sha"):
                facts["flashed"] = None         # flashed from somewhere else since / その後、別の所から書き込まれた
            if found["role"]:
                facts["told"] = ""              # the firmware knows better / 中身のほうが確か
        self.learn(found["port"], found["serial"], looked=True, **facts)

    def only_flashed_code(self) -> str:
        """The code flashed from this page, when there is no doubt which vehicle it is
        この画面から書き込んだコード。どの機体のことか迷わないときだけ"""
        codes = [v["flashed"]["code"] for v in self._known.values() if v.get("flashed")]
        return codes[0] if len(codes) == 1 and sum(role(v) == identity.VEHICLE for v in self._known.values()) == 1 else ""

    def known(self, serial: str) -> dict:
        return self._known.get(serial, {})

    def find(self, port: str, serial: str) -> Optional[dict]:
        return next((d for d in self.devices if (d["serial"] == serial if serial else d["port"] == port and not d["serial"])), None)


def role(device: dict) -> str:
    return device.get("role") or device.get("told") or ""


def look(engine, runner, port: str = "") -> List[dict]:
    """Read the firmware of the devices / 機器のファームウェアを読む"""
    from .engine import sf
    found: List[dict] = []

    def line(text: str) -> None:
        if text.startswith(JSON_MARK):
            found.extend(json.loads(text[len(JSON_MARK):]))
        else:
            engine.log(text)
    cmd, env = sf(engine.root, "devices", "--json", *(["-p", port] if port else []))
    if runner.run(cmd, engine.root, env, on_line=line) != 0:
        raise ExperimentError("機器を調べられませんでした。実行の記録を見てください", "Could not look at the devices. See the output")
    for d in found:
        engine.vehicles.read(d)
    return found


def image_of(root: Path, target: str) -> Path:
    return root / "firmware" / target / "build" / "stampfly_vehicle.bin"


def flash(engine, target: str, port: str, serial: str, runner) -> None:
    """Build, make sure of the device, write / ビルドし、相手を確かめ、書き込む"""
    from .engine import Cancelled, sf
    name = target[len("apps/"):] if target.startswith("apps/") else ""
    engine._stage("fw", "run")
    code = workspace.fingerprint(engine.root, target)
    cmd, env = sf(engine.root, *(("app", "build", name) if name else ("build", "vehicle")))
    if runner.run(cmd, engine.root, env) != 0:
        raise ExperimentError("機体用のビルドに失敗しました。機体には触っていません。実行の記録を見てください", "The build for the vehicle failed. The vehicle was not touched. See the output")
    engine._stage("fw", "ok")

    config = workspace.local_config(engine.root)        # the build may have completed it / ビルドが書き足すことがある
    engine._stage("who", "run")
    now_at = serial_port.port_of(serial, wait_s=3)          # its port may have changed / ポート名は変わりうる
    if now_at is None:
        raise ExperimentError("機体が USB から外れました。つなぎ直してください", "The vehicle is no longer on USB. Connect it again")
    found = look(engine, runner, now_at)
    if len(found) != 1 or found[0]["serial"] != serial:
        raise ExperimentError("書き込む相手が入れ替わりました。書き込んでいません。もう一度選んでください", "The device on that port changed. Nothing was written. Choose again")
    device = found[0]
    if device["error"]:
        raise ExperimentError("機体の中身を読めませんでした。書き込んでいません。USB をつなぎ直し、`sf monitor` を開いていたら閉じてください",
                              "Could not read the vehicle. Nothing was written. Reconnect the USB cable, and close `sf monitor` if it is open")
    if (device["role"] or engine.vehicles.known(serial).get("told")) != identity.VEHICLE:
        raise ExperimentError("機体だと確かめられなかったので、書き込んでいません", "Nothing was written: this could not be confirmed to be the vehicle")
    engine._stage("who", "ok")

    # `sf flash` looks the device up once more by its serial number, right before it writes
    # `sf flash` は、書き込む直前にもう一度、シリアル番号で機器を探す
    engine._stage("ready", "run")
    writing = threading.Timer(WRITE_LIMIT_S, runner.cancel)
    engine.vehicles.learn(now_at, serial, flashed=None)

    def line(text: str) -> None:
        if text.startswith(WRITE_MARK):
            # Noted before the first byte, so that it stays true if we are stopped or the PC goes down
            # 最初の 1 バイトより前に残す。途中で止められても、PC が落ちても、正しいままになる
            engine.vehicles.learn(now_at, serial, firmware=None, flashed=None, told=identity.VEHICLE, role="", factory=False, error="half")
            engine._stage("ready", "ok")
            engine._stage("write", "run")
            writing.start()
        else:
            engine.log(text)
    cmd, env = sf(engine.root, *(("app", "flash", name) if name else ("flash", "vehicle")), "--serial", serial)
    try:
        code_out = runner.run(cmd, engine.root, env, on_line=line)
    except Cancelled:
        engine.vehicles.learn(now_at, serial, error="half")
        raise
    finally:
        writing.cancel()
    if code_out != 0 and engine.stages.get("write") != "run":
        raise ExperimentError("書き込みを始める前に止まりました。機体の中身は変わっていません。実行の記録を見てください", "It stopped before writing. The vehicle is unchanged. See the output")
    if code_out != 0:
        raise ExperimentError("書き込みに失敗しました。機体の中身は途中までかもしれません。つなぎ直して、もう一度書き込んでください",
                              "Flashing failed, and the vehicle may hold only part of the firmware. Reconnect it and flash again")
    firmware = identity.read_image(image_of(engine.root, target))
    # `sf flash` builds once more first, so an edit made meanwhile went in too
    # `sf flash` は先にもう一度ビルドするので、その間の変更も入る
    same = workspace.fingerprint(engine.root, target) == code and workspace.local_config(engine.root) == config
    engine.vehicles.learn(now_at, serial, role=identity.VEHICLE, told="", factory=False, error="",
                          firmware=firmware.__dict__ if firmware else None,
                          flashed={"sha": firmware.sha, "code": code, "config": config, "target": target, "time": time.time()} if firmware and same else None)
    engine._stage("write", "ok")


def listen(address: str, runner, seconds: float = LISTEN_S) -> dict:
    """Receive telemetry for a moment, and say what is wrong when none comes
    テレメトリを少しの間受け取る。来なければ、何が悪そうかを言う"""
    from .engine import Cancelled
    result = {"ok": False, "address": address, "time": time.time(), "why": "", "voltage": None, "rate": 0, "lost": 0, "state": "", "detail": ""}
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:     # sends nothing; asks which way is out / 何も送らない。どこから出るかを聞く
            s.connect((address, 9))
            mine = s.getsockname()[0]
    except OSError as e:
        return {**result, "why": "unreachable", "detail": str(e)}
    if address == AP_ADDRESS and not mine.startswith("192.168.10."):
        return {**result, "why": "other_network", "detail": mine}

    if any(time.time() - p.stat().st_mtime < 5 for p in (paths.root() / "logs").glob("**/*.partial")):
        return {**result, "why": "recording"}       # our request would end that recording / 頼むと、その記録が止まる

    capture_module = _udp_capture()
    capture = capture_module.UDPTelemetryCapture(address)

    class Stop:             # the page's own Stop button / 画面の「止める」
        name = "STOP"

        @property
        def signum(self):
            return 1 if runner.cancelled else None
    try:
        capture.capture(seconds, stop_request=Stop())
    except ConnectionResetError:    # Windows, when nobody is at that port / Windows で、そのポートに誰もいないとき
        return {**result, "why": "silent"}
    except OSError as e:        # macOS says "No route to host" when Local Network is not allowed / macOS は許可がないとこう言う
        return {**result, "why": "refused", "detail": str(e)}
    finally:
        if capture.sock:
            capture.sock.close()
    if runner.cancelled:
        raise Cancelled()
    status = (capture.samples.get(capture_module.PKT_STATUS) or [None])[-1]
    packets = capture.packet_count.get(capture_module.PKT_UNIFIED, 0)
    if not status and not packets:
        return {**result, "why": "silent"}
    result.update(ok=True, rate=round(packets * 8 / seconds), lost=capture.seq_gaps.get(capture_module.PKT_UNIFIED, 0), sent=packets)
    if status:
        n = status["flight_state"]
        result.update(voltage=round(status["voltage"], 2), state=STATES[n] if n < len(STATES) else str(n))
    return result


def _udp_capture():
    folder = str(paths.root() / "tools" / "log_analyzer")
    sys.path.insert(0, folder)
    try:
        import udp_capture
    finally:
        sys.path.remove(folder)
    return udp_capture
