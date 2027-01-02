"""
The real vehicle in sf dashboard, and sf devices: telling devices apart, flashing, Wi-Fi
sf dashboard の実機の部分と sf devices の試験: 機器の見分け、書き込み、Wi-Fi

No device is used. esptool, the list of USB ports, and `sf` are replaced; the
telemetry comes over a real socket of this PC.
機器は使わない。esptool、USB ポートの一覧、`sf` は代役に置き換える。テレメトリは、この PC の
本物のソケットで受け取る。
"""

import json
import socket
import struct
import subprocess
import sys
import threading
import time

import pytest

from sfcli.commands import devices, flash
from sfcli.dashboard import engine as engine_module
from sfcli.dashboard import experiment as xp
from sfcli.dashboard import vehicle, workspace
from sfcli.utils import device_identity as identity, serial_port
from sfcli.utils.paths import paths
from sfcli.utils.serial_port import SerialPort

ONE, TWO = "F4:12:FA:00:00:01", "F4:12:FA:00:00:02"
WRITE = f"flash vehicle --serial {TWO}"


def _desc(project, sha=b"\x01" * 32):
    return struct.pack("<I12x32s32s16s16s32s32s", identity.DESC_MAGIC, b"1", project.encode(), b"10:00:00", b"Jan  1 2027", b"v5.5.2", sha).ljust(256, b"\0")


# --- What a device is / 機器は何か ---

def test_the_project_name_tells_the_role():
    assert identity.role_of(identity.parse(_desc("stampfly_vehicle"))) == (identity.VEHICLE, False)
    assert identity.role_of(identity.parse(_desc("firmware_controller"))) == (identity.CONTROLLER, False)
    assert identity.role_of(identity.parse(_desc("arduino-lib-builder"))) == ("", False)
    assert identity.parse(b"\xff" * 256) is None and identity.parse(b"") is None


def test_the_names_are_those_of_the_projects():
    """A renamed project would make every device unknown / 名前が変わると、どの機器も見分けられなくなる"""
    for folder, role in (("vehicle", identity.VEHICLE), ("workshop", identity.VEHICLE), ("controller", identity.CONTROLLER)):
        text = (paths.firmware() / folder / "CMakeLists.txt").read_text(encoding="utf-8")
        assert any(f"project({name})" in text and r == role for name, r in identity.ROLES.items())


@pytest.mark.parametrize("folder", ["vehicle", "controller"])
def test_the_application_is_where_we_read_it(folder):
    rows = [[c.strip() for c in x.split(",")] for x in (paths.firmware() / folder / "partitions.csv").read_text(encoding="utf-8").splitlines() if not x.startswith("#")]
    assert min(int(r[3], 16) for r in rows if len(r) > 3 and r[1] == "app") == identity.APP_ADDRESS


@pytest.mark.parametrize("role", [identity.VEHICLE, identity.CONTROLLER])
def test_the_factory_firmware_is_recognised(role):
    found = identity.read_image(paths.firmware() / "legacy" / identity.FACTORY[role], identity.APP_ADDRESS)
    assert identity.role_of(found) == (role, True)


def test_reading_a_device(monkeypatch):
    def esptool(cmd, **kw):
        assert cmd[1:3] == ["-m", "esptool"] and "write_flash" not in cmd and cmd[cmd.index("read_flash") + 1] == "0x10020"
        open(cmd[-1], "wb").write(_desc("stampfly_vehicle"))
        return subprocess.CompletedProcess(cmd, 0, "", "")
    monkeypatch.setattr(identity.subprocess, "run", esptool)
    assert identity.read_device("COM3", ONE).role == identity.VEHICLE
    monkeypatch.setattr(identity.subprocess, "run", lambda cmd, **kw: subprocess.CompletedProcess(cmd, 2, "esptool v4\nA fatal error occurred: port is busy\n", ""))
    d = identity.read_device("COM3", ONE)
    assert d.role == "" and "busy" in d.error


def test_sf_devices_prints_one_line_for_programs(monkeypatch, capsys):
    monkeypatch.setattr(identity, "connected", lambda: [SerialPort("COM3", 0x303A, 0x1001, ONE), SerialPort("COM4", 0x303A, 0x1001, TWO)])
    monkeypatch.setattr(devices.platform, "esp_idf_path", lambda: paths.root())
    monkeypatch.setattr(devices.espidf, "verify_idf_env", lambda env: None)
    monkeypatch.setattr(serial_port, "port_of", lambda serial, wait_s=0: "COM7")        # restarted under another name / 再起動で名前が変わった
    monkeypatch.setattr(identity, "read_device", lambda port, serial, env: identity.Device(port, serial, identity.VEHICLE, False, identity.parse(_desc("stampfly_vehicle"))))
    assert devices.run(type("A", (), {"port": "COM4", "json": True})) == 0
    line = [x for x in capsys.readouterr().out.splitlines() if x.startswith(devices.JSON_MARK)]
    (d,) = json.loads(line[0][len(devices.JSON_MARK):])
    assert d["port"] == "COM7" and d["serial"] == TWO and d["role"] == "vehicle" and d["firmware"]["project"] == "stampfly_vehicle"


# --- Flashing from the page / 画面からの書き込み ---

@pytest.fixture
def bench(tmp_path, monkeypatch):
    """Two devices on USB and an `sf` that only notes what it was asked
    USB の 2 台の機器と、頼まれたことを書き留めるだけの `sf`"""
    (tmp_path / "firmware/vehicle/main").mkdir(parents=True)
    (tmp_path / "firmware/vehicle/main/a.cpp").write_text("one", encoding="utf-8")
    (tmp_path / "firmware/vehicle/build").mkdir()

    class Bench:
        ports = {"COM3": ONE, "COM4": TWO}
        inside = {ONE: "firmware_controller", TWO: "stampfly_vehicle"}
        fails = ""
        asked = []
        during = staticmethod(lambda cmd: None)         # before the command does anything / コマンドが何かをする前
        writing = staticmethod(lambda cmd: None)        # after writing has begun / 書き込みが始まった後
    b = Bench()
    b.asked = []
    monkeypatch.setattr(serial_port, "list_serial_ports", lambda: [SerialPort(p, 0x303A, 0x1001, s) for p, s in b.ports.items()])
    wait = serial_port.port_of
    monkeypatch.setattr(serial_port, "port_of", lambda serial, wait_s=0: wait(serial, 0))
    monkeypatch.setattr(engine_module, "sf", lambda root, *args: (list(args), {}))

    def run(self, cmd, cwd, env=None, data=None, on_line=None):
        b.asked.append(" ".join(cmd))
        b.during(cmd)
        if self.cancelled:
            raise engine_module.Cancelled()
        if b.fails and " ".join(cmd).startswith(b.fails):
            return 1
        if cmd[0] == "devices":
            only = cmd[cmd.index("-p") + 1] if "-p" in cmd else None
            found = []
            for p, s in b.ports.items():
                if only in (None, p):
                    fw = identity.parse(_desc(b.inside[s])) if b.inside[s] not in ("", "busy") else None
                    role, factory = identity.role_of(fw)
                    found.append(identity.Device(p, s, role, factory, fw, "busy" if b.inside[s] == "busy" else "").as_dict())
            (on_line or self.on_line)(devices.JSON_MARK + " " + json.dumps(found))
        if "flash" in cmd:
            (on_line or self.on_line)(flash.WRITE_MARK)
            b.writing(cmd)
            if self.cancelled:
                raise engine_module.Cancelled()
            if b.fails == "writing":
                return 2
        if cmd[0] == "flash":
            (tmp_path / "firmware/vehicle/build/stampfly_vehicle.bin").write_bytes(b"\xe9" * 32 + _desc("stampfly_vehicle", b"\x07" * 32))
        return 0
    monkeypatch.setattr(engine_module.Runner, "run", run)
    b.engine = engine_module.Engine(tmp_path, tmp_path / "runs")
    b.engine.refresh_devices()
    return b


def _do(b, started):
    assert started
    end = time.time() + 20
    while b.engine.job and time.time() < end:
        time.sleep(0.01)
    assert b.engine.job is None
    return b.engine.message


def _device(b, serial):
    return b.engine.vehicles.find("", serial)


def test_nothing_is_flashed_before_the_device_is_known(bench):
    for serial in (ONE, TWO):
        with pytest.raises(xp.ExperimentError):
            bench.engine.start_flash("COM3", serial)


def test_only_the_vehicle_is_flashed(bench):
    e = bench.engine
    _do(bench, e.start_look())
    assert vehicle.role(_device(bench, ONE)) == "controller" and vehicle.role(_device(bench, TWO)) == "vehicle"
    with pytest.raises(xp.ExperimentError):
        e.start_flash("COM3", ONE)
    bench.asked.clear()
    _do(bench, e.start_flash("COM4", TWO))
    assert bench.asked == ["build vehicle", "devices --json -p COM4", WRITE]
    flashed = _device(bench, TWO)["flashed"]
    assert flashed["code"] == workspace.fingerprint(e.root, "vehicle") and flashed["sha"] == "07" * 32


def test_the_port_is_looked_up_again_by_serial_number(bench):
    _do(bench, bench.engine.start_look())
    bench.during = lambda cmd: cmd[0] == "build" and setattr(bench, "ports", {"COM4": ONE, "COM9": TWO})
    _do(bench, bench.engine.start_flash("COM4", TWO))
    assert bench.asked[-2:] == ["devices --json -p COM9", WRITE]


@pytest.mark.parametrize("trouble", [
    lambda b, cmd: cmd[0] == "build" and setattr(b, "ports", {"COM4": ONE}),                                     # unplugged / 抜かれた
    lambda b, cmd: cmd[0] == "build" and setattr(b, "inside", {ONE: "stampfly_vehicle", TWO: "firmware_controller"}),     # another firmware since / 中身が変わった
    lambda b, cmd: cmd[0] == "build" and setattr(b, "inside", {ONE: "firmware_controller", TWO: "busy"}),                  # cannot be read / 読めない
    lambda b, cmd: cmd[0] == "devices" and setattr(b, "ports", {"COM4": ONE}),                                   # swapped at the last moment / 直前に入れ替わった
])
def test_nothing_is_written_when_the_device_is_in_doubt(bench, trouble):
    _do(bench, bench.engine.start_look())
    bench.during = lambda cmd: trouble(bench, cmd)
    assert _do(bench, bench.engine.start_flash("COM4", TWO))
    assert not any(x.startswith("flash") for x in bench.asked) and bench.engine.stages["who"] == "ng"


def test_a_failed_build_does_not_touch_the_vehicle(bench):
    _do(bench, bench.engine.start_look())
    bench.asked.clear()
    bench.fails = "build"
    _do(bench, bench.engine.start_flash("COM4", TWO))
    assert bench.asked == ["build vehicle"] and bench.engine.stages == {"fw": "ng"}


def test_a_failed_flash_can_be_repeated(bench):
    _do(bench, bench.engine.start_look())
    bench.fails = "writing"
    _do(bench, bench.engine.start_flash("COM4", TWO))
    d = _device(bench, TWO)
    assert d["firmware"] is None and d["flashed"] is None and d["error"] == "half" and vehicle.role(d) == "vehicle"
    bench.fails, bench.inside = "", {ONE: "firmware_controller", TWO: ""}
    _do(bench, bench.engine.start_flash("COM4", TWO))
    assert _device(bench, TWO)["flashed"] and not _device(bench, TWO)["error"]


def test_an_edit_during_flashing_is_not_called_the_checked_code(bench):
    _do(bench, bench.engine.start_look())
    source = bench.engine.root / "firmware/vehicle/main/a.cpp"
    bench.during = lambda cmd: cmd[0] == "flash" and source.write_text("two", encoding="utf-8")
    _do(bench, bench.engine.start_flash("COM4", TWO))
    assert _device(bench, TWO)["firmware"] and _device(bench, TWO)["flashed"] is None


def test_flashed_elsewhere_since_is_noticed(bench):
    _do(bench, bench.engine.start_look())
    _do(bench, bench.engine.start_flash("COM4", TWO))
    _do(bench, bench.engine.start_look())           # the stand-in answers with another build / 代役は別のビルドを答える
    assert _device(bench, TWO)["flashed"] is None


def test_the_user_can_name_a_device_only_when_its_firmware_does_not(bench):
    bench.inside = {ONE: "firmware_controller", TWO: "arduino-lib-builder"}
    with pytest.raises(xp.ExperimentError):
        bench.engine.tell_role("COM4", TWO, "vehicle")          # not looked at yet / まだ調べていない
    _do(bench, bench.engine.start_look())
    with pytest.raises(xp.ExperimentError):
        bench.engine.tell_role("COM3", ONE, "vehicle")
    with pytest.raises(xp.ExperimentError):
        bench.engine.tell_role("COM4", TWO, "toaster")
    bench.engine.tell_role("COM4", TWO, "vehicle")
    _do(bench, bench.engine.start_flash("COM4", TWO))
    assert bench.asked[-1] == WRITE


def test_what_is_known_survives_a_restart_but_not_without_a_serial_number(bench):
    bench.ports = {"COM3": "", "COM4": TWO}
    bench.inside[""] = "stampfly_vehicle"
    bench.engine.refresh_devices()
    _do(bench, bench.engine.start_look())
    again = engine_module.Engine(bench.engine.root, bench.engine.runs_dir)
    again.refresh_devices()
    roles = {d["port"]: vehicle.role(d) for d in again.vehicles.devices}
    assert roles == {"COM3": "", "COM4": "vehicle"}


@pytest.mark.parametrize("text", ["", "[]", '{"a": 1}', "{"])
def test_a_damaged_store_is_ignored(tmp_path, text, monkeypatch):
    monkeypatch.setattr(identity, "connected", lambda: [SerialPort("COM3", 0x303A, 0x1001, ONE)])
    (tmp_path / "devices.json").write_text(text, encoding="utf-8")
    v = vehicle.Vehicles(tmp_path / "devices.json")
    assert v.refresh() and vehicle.role(v.devices[0]) == ""


def test_flashing_cannot_be_stopped_halfway(bench):
    _do(bench, bench.engine.start_look())
    refused = []

    def during(cmd):
        if cmd[0] == "flash":
            try:
                bench.engine.cancel()
            except xp.ExperimentError as e:
                refused.append(e)
    bench.writing = during
    _do(bench, bench.engine.start_flash("COM4", TWO))
    assert refused and _device(bench, TWO)["flashed"]


def test_a_write_that_was_cut_off_leaves_no_claim(bench):
    """Ctrl-C in the terminal, or the power of the PC / 端末の Ctrl-C や、PC の電源断"""
    e = bench.engine
    _do(bench, e.start_look())
    _do(bench, e.start_flash("COM4", TWO))
    assert _device(bench, TWO)["flashed"]
    seen = []

    def writing(cmd):
        seen.append(json.loads((e.runs_dir / "devices.json").read_text(encoding="utf-8"))[TWO])
        e.cancel(at_once=True)
    bench.writing = writing
    _do(bench, e.start_flash("COM4", TWO))
    for d in seen + [_device(bench, TWO)]:
        assert d["flashed"] is None and d["error"] == "half"


def test_a_failure_before_writing_is_not_called_half_written(bench):
    _do(bench, bench.engine.start_look())
    bench.fails = "flash"
    _do(bench, bench.engine.start_flash("COM4", TWO))
    d = _device(bench, TWO)
    assert d["firmware"] and not d["error"] and "write" not in bench.engine.stages


def test_the_device_may_be_off_usb_for_a_moment_after_the_look(bench, monkeypatch):
    _do(bench, bench.engine.start_look())
    both = dict(bench.ports)
    bench.during = lambda cmd: setattr(bench, "ports", {"COM3": ONE} if "flash" in cmd else both)
    bench.writing = lambda cmd: setattr(bench, "ports", both)
    _do(bench, bench.engine.start_flash("COM4", TWO))
    assert _device(bench, TWO)["flashed"]


def test_settings_of_the_build_count_too(bench):
    root = bench.engine.root
    _do(bench, bench.engine.start_look())
    bench.during = lambda cmd: cmd[0] == "build" and (root / "firmware/vehicle/sdkconfig").write_text("A=1", encoding="utf-8")
    _do(bench, bench.engine.start_flash("COM4", TWO))       # the first build makes sdkconfig / 最初のビルドが sdkconfig を作る
    bench.engine.refresh_code()
    assert _device(bench, TWO)["flashed"]["config"] == bench.engine.code["config"] != ""
    before = bench.engine.code
    (root / "firmware/vehicle/sdkconfig").write_text("A=2", encoding="utf-8")
    bench.engine.refresh_code()
    assert bench.engine.code["config"] != before["config"] and bench.engine.code["fingerprint"] == before["fingerprint"]
    (root / "firmware/vehicle/partitions.csv").write_text("x", encoding="utf-8")
    bench.engine.refresh_code()
    assert bench.engine.code["fingerprint"] != before["fingerprint"]


def test_a_device_without_a_serial_number_is_not_flashed_from_the_page(bench):
    bench.ports, bench.inside[""] = {"COM3": ""}, "stampfly_vehicle"
    _do(bench, bench.engine.start_look())
    assert vehicle.role(bench.engine.vehicles.find("COM3", "")) == "vehicle"
    with pytest.raises(xp.ExperimentError):
        bench.engine.start_flash("COM3", "")
    bench.ports = {}
    bench.engine.refresh_devices()
    bench.ports = {"COM3": ""}                              # maybe another device / 別の機器かもしれない
    bench.engine.refresh_devices()
    assert vehicle.role(bench.engine.vehicles.find("COM3", "")) == ""


def test_a_failure_to_list_the_ports_changes_nothing(bench, monkeypatch):
    _do(bench, bench.engine.start_look())

    def broken():
        raise OSError("device vanished")
    monkeypatch.setattr(serial_port, "list_serial_ports", broken)
    bench.engine.refresh_devices()
    assert len(bench.engine.vehicles.devices) == 2


def test_waiting_for_a_device_that_restarts(monkeypatch):
    lists = [[], [SerialPort("/dev/ttyACM1", 0x303A, 0x1001, ONE)], [SerialPort("/dev/ttyACM1", 0x303A, 0x1001, ONE), SerialPort("/dev/ttyACM0", 0x303A, 0x1001, TWO)]]
    monkeypatch.setattr(serial_port, "list_serial_ports", lambda: lists.pop(0) if len(lists) > 1 else lists[0])
    monkeypatch.setattr(serial_port.time, "sleep", lambda s: None)
    assert serial_port.port_of(TWO) == "/dev/ttyACM0"
    assert serial_port.port_of("", 0) is None and serial_port.port_of("no such", 0) is None


@pytest.mark.parametrize("there", [True, False])
def test_sf_flash_writes_by_serial_number(tmp_path, monkeypatch, capsys, there):
    build = tmp_path / "vehicle/build"
    build.mkdir(parents=True)
    (build / "flash_args").write_text("", encoding="utf-8")
    calls = []

    def run(cmd, **kw):
        calls.append(cmd)
        return subprocess.CompletedProcess(cmd, 0)

    def port_of(serial, wait_s=0):
        assert calls and serial == TWO         # looked up after the build / ビルドの後で探す
        return "COM9" if there else None
    monkeypatch.setattr(type(paths), "firmware_target_dir", lambda self, target: tmp_path / target)
    monkeypatch.setattr(flash.platform, "esp_idf_path", lambda: tmp_path)
    monkeypatch.setattr(flash.espidf, "verify_idf_env", lambda env: None)
    monkeypatch.setattr(flash.subprocess, "run", run)
    monkeypatch.setattr(serial_port, "port_of", port_of)
    assert flash.run(flash.make_run_args(serial=TWO)) == (0 if there else 1)
    written = [c for c in calls if "write_flash" in c]
    assert [c[c.index("-p") + 1] for c in written] == (["COM9"] if there else [])
    assert (flash.WRITE_MARK in capsys.readouterr().out) == there


def test_an_app_is_flashed_with_its_own_command(bench):
    (bench.engine.root / "firmware/apps/mine").mkdir(parents=True)
    (bench.engine.root / "firmware/apps/mine/app.yaml").write_text("type: embedded", encoding="utf-8")
    _do(bench, bench.engine.start_look())
    bench.asked.clear()
    bench.engine.set_target("apps/mine")
    _do(bench, bench.engine.start_flash("COM4", TWO))
    assert bench.asked == ["app build mine", "devices --json -p COM4", f"app flash mine --serial {TWO}"]


# --- Wi-Fi ---

class _Runner:
    cancelled = False


def _status(voltage, state):
    body = struct.pack("<BHB", 0x4F, 0, 1) + struct.pack("<IfBBBB", 5000, voltage, state, 255, 0, 1) + struct.pack("<9f", *[1.0] * 9) + struct.pack("<f", 200.0)
    x = 0
    for b in body:
        x ^= b
    return body + bytes([x])


@pytest.fixture
def air():
    """A socket in place of the vehicle on port 8890 / 機体の代わりに 8890 番で待つソケット"""
    pytest.importorskip("numpy")
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.bind(("127.0.0.1", 8890))
    except OSError:
        pytest.skip("port 8890 is in use")
    yield s
    s.close()


def test_data_from_the_vehicle(air):
    def answer():
        _, who = air.recvfrom(64)
        air.sendto(_status(3.97, 1), who)
    threading.Thread(target=answer, daemon=True).start()
    got = vehicle.listen("127.0.0.1", _Runner(), seconds=0.5)
    assert got["ok"] and got["voltage"] == 3.97 and got["state"] == "IDLE_GROUND"


def test_a_recording_on_this_pc_is_left_alone(air, tmp_path, monkeypatch):
    (tmp_path / "logs").mkdir()
    (tmp_path / "logs/flight.sflog.zip.partial").write_bytes(b"x")
    monkeypatch.setattr(vehicle.paths, "root", lambda: tmp_path)
    assert vehicle.listen("127.0.0.1", _Runner())["why"] == "recording"
    air.settimeout(0.1)
    with pytest.raises(OSError):
        air.recvfrom(64)


def test_a_silent_vehicle(air):
    got = vehicle.listen("127.0.0.1", _Runner(), seconds=0.3)
    assert not got["ok"] and got["why"] == "silent"


def test_a_pc_on_another_network_is_told_so(monkeypatch):
    class Elsewhere:
        def __init__(self, *a): pass
        def __enter__(self): return self
        def __exit__(self, *a): pass
        def connect(self, a): pass
        def getsockname(self): return ("10.0.0.5", 1)
    monkeypatch.setattr(vehicle.socket, "socket", Elsewhere)
    assert vehicle.listen(vehicle.AP_ADDRESS, _Runner())["why"] == "other_network"


def test_the_states_are_those_of_the_firmware():
    import re
    text = (paths.firmware() / "vehicle/components/sf_state/include/flight_state.hpp").read_text(encoding="utf-8")
    found = re.findall(r"^\s+([A-Z_]+)\s*=\s*(\d+),", text[text.index("enum class FlightState"):].split("};")[0], re.M)
    assert [n for n, _ in found] == list(vehicle.STATES)


def test_only_an_ip_address_is_accepted(bench):
    for bad in ("vehicle.local", "1.2.3", "192.168.10.1; x"):
        with pytest.raises(xp.ExperimentError):
            bench.engine.start_link(bad)
