#!/usr/bin/env python3
"""
stream_probe.py - standalone diagnostic: does the vehicle keep streaming telemetry for 30 s?
stream_probe.py - 単独で動く診断: 機体が 30 秒間テレメトリを送り続けるか。

Run it ALONE, on the ground, with the PC joined to the vehicle's WiFi (props off):
  cd /Users/kouhei/tmp/github/ecosystem-nextlap
  python3 tools/sysid/stream_probe.py
Four phases of 30 s each (8 s rest between them), same logger as `sf log wifi`:
  1 plain      logger only, stall recovery OFF           (control / 対照)
  2 +CLI       telnet CLI (TCP 23) opened at 5 s, `status`, closed at 8 s
  3 +SDK       API socket (UDP 8889) 'command' at 5 s, closed at 8 s
  4 recovery   logger only, stall recovery ON (start re-sent after 2 s of silence)
Per phase it prints packets, covered vehicle seconds vs wall seconds, the second at which the
stream stopped (if it did), heartbeat errors, and a one-line verdict. Everything is also written
to logs/stream_probe_<time>.txt.
4 つの局面（各 30 秒、間に 8 秒休む）。局面ごとにパケット数、機体時間で取れた秒数と実時間、
配信が止まった時刻、ハートビートのエラー数、1 行の判定を表示し、logs/stream_probe_<時刻>.txt にも保存する。
"""
import datetime as dt
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path = [p for p in sys.path if p and Path(p).resolve() != Path(__file__).resolve().parent]
for _p in (ROOT / "tools" / "log_analyzer", ROOT / "tools" / "stampfly_py", ROOT / "lib"):
    sys.path.insert(0, str(_p))

PHASE_S = 30.0
REST_S = 8.0


def main(ip="192.168.10.1") -> int:
    import udp_capture as u
    import sfcli, stampfly  # noqa: E401
    out_path = ROOT / "logs" / f"stream_probe_{dt.datetime.now():%Y%m%d_%H%M%S}.txt"
    out_path.parent.mkdir(exist_ok=True)
    fh = open(out_path, "w")

    def emit(msg=""):
        print(msg, flush=True)
        fh.write(msg + "\n")
        fh.flush()

    emit(f"stream_probe  {dt.datetime.now().isoformat(timespec='seconds')}  ip={ip}")
    emit(f"code: sfcli={sfcli.__file__}  logger={u.__file__}")

    def cli_session():
        import asyncio
        from sfcli.utils.vehicle_connection import VehicleCLI

        async def go():
            cli = VehicleCLI()
            await cli.connect(ip, timeout=5.0)
            await cli.send_command("status", timeout=5.0)
            await asyncio.sleep(3.0)
            await cli.disconnect()
        asyncio.run(go())

    def sdk_session():
        fly = stampfly.StampFly(ip)
        try:
            fly.connect()
            time.sleep(3.0)
        finally:
            fly.close()

    phases = [("1 plain (recovery OFF)", None, None),
              ("2 +telnet CLI at 5 s", 5.0, cli_session),
              ("3 +SDK 'command' at 5 s", 5.0, sdk_session),
              ("4 plain (recovery ON)", None, "recover")]
    verdicts = []
    for name, t_action, action in phases:
        emit(f"\n=== phase {name} ===")
        cap = u.UDPTelemetryCapture(ip, u.UDP_LOG_PORT)
        cap.restart_after_s = 2.0 if action == "recover" else None
        th = threading.Thread(target=lambda: cap.capture(PHASE_S), daemon=True)
        t0 = time.time()
        th.start()
        done = False
        last_n, last_change, stall_at, grew = 0, 0.0, None, False
        while th.is_alive():
            time.sleep(0.5)
            t = time.time() - t0
            if t_action is not None and not done and t >= t_action and callable(action):
                done = True
                try:
                    action()
                    emit(f"  t={t:4.1f}s  {action.__name__} done")
                except Exception as exc:  # noqa: BLE001
                    emit(f"  t={t:4.1f}s  {action.__name__} FAILED: {exc!r}")
            n = cap.sample_count.get(u.PKT_IMU_ESKF, 0)
            if n > last_n:
                last_n, last_change, grew = n, t, True
            elif grew and stall_at is None and t - last_change >= 2.0:
                stall_at = last_change
                emit(f"  stream stopped at t={stall_at:.1f}s (no IMU data for 2 s)")
        wall = (cap.end_time or time.time()) - cap.start_time
        covered = cap.sample_count.get(u.PKT_IMU_ESKF, 0) / 400.0
        packets = sum(cap.packet_count.values())
        ok = wall > 0 and covered >= 0.9 * wall
        verdict = ("OK: covered %.1f s of %.1f s" % (covered, wall)) if ok else (
            "STALL: covered only %.1f s of %.1f s; stopped at %s" % (
                covered, wall, f"{stall_at:.1f}s" if stall_at is not None else "n/a (never started?)"))
        emit(f"  packets={packets}  covered={covered:.1f}s  wall={wall:.1f}s  restarts={cap.restarts} "
             f"{[round(x, 1) for x in cap.restart_times]}  heartbeat_errors={cap.heartbeat_errors} "
             f"{cap.last_heartbeat_error or ''}  hb_max_gap={cap.heartbeat_max_gap_s:.1f}s rx_max_gap={cap.rx_max_gap_s:.1f}s")
        emit(f"  verdict: {verdict}")
        verdicts.append((name, verdict))
        time.sleep(REST_S)   # let the vehicle's 5 s watchdog end the previous stream / 前回の配信を機体側で終わらせる
    emit("\n=== summary ===")
    for name, v in verdicts:
        emit(f"  {name:28s} {v}")
    emit(f"\nsaved: {out_path}")
    fh.close()
    return 0


if __name__ == "__main__":
    sys.exit(main(*(sys.argv[1:2])))
