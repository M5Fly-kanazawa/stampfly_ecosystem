"""
Judge a flight from its flight-log bundle (.sflog.zip)
フライトログ一式（.sflog.zip）から飛行の合否を判定する

The SILS and the vehicle write the same bundle, so this code serves both. The
SILS adds the physical truth; it is used for the verdict when present, so that
a wrong state estimate cannot hide a bad flight.

SILS も実機も同じ一式を書くので、このコードは両方に使える。SILS には物理の真値が
加わる。真値があるときはそれで判定し、推定の誤りが悪い飛行を隠さないようにする。
"""

import math
from pathlib import Path
from typing import Dict, List, Optional

LANDED_HEIGHT_M = 0.10
LIFTOFF_HEIGHT_M = 0.10
CURVE_POINTS = 600


def _tilt_deg(df):
    import numpy as np
    up = 1 - 2 * (df["quat_x"].to_numpy() ** 2 + df["quat_y"].to_numpy() ** 2)
    return np.degrees(np.arccos(np.clip(up, -1, 1)))


def _signals(position, attitude) -> Dict[str, tuple]:
    """signal name -> (time [s], values) / 信号名 →（時刻 [s], 値）"""
    import numpy as np
    out = {}
    if position is not None and len(position):
        t = position["timestamp_us"].to_numpy() * 1e-6
        x, y = position["pos_x"].to_numpy(), position["pos_y"].to_numpy()
        height = -position["pos_z"].to_numpy()          # NED
        up = np.nonzero(height > LIFTOFF_HEIGHT_M)[0]
        i0 = up[0] if len(up) else 0
        out["height"] = (t, height)
        out["drift"] = (t, np.hypot(x - x[i0], y - y[i0]))
        out["speed"] = (t, np.sqrt(sum(position[c].to_numpy() ** 2 for c in ("vel_x", "vel_y", "vel_z"))))
    if attitude is not None and len(attitude):
        out["tilt"] = (attitude["timestamp_us"].to_numpy() * 1e-6, _tilt_deg(attitude))
    return out


def _check(key: str, ok: bool, value: Optional[float] = None, unit: str = "") -> dict:
    # JSON has no NaN; a browser would refuse the whole result
    # JSON に NaN はない。混ざるとブラウザが結果全体を読めなくなる
    value = value if value is not None and math.isfinite(value) else None
    return {"key": key, "ok": bool(ok), "value": value, "unit": unit}


def judge(bundle: Path, exp: dict, starts: List[float]) -> dict:
    """Verdict, checks and curves of one flight.
    starts: start time of each step on the log's clock [s].
    1 回の飛行の合否・各条件・波形。starts は各手順の開始時刻（ログの時計、[s]）。"""
    import numpy as np
    import sflog
    from .experiment import SIGNALS

    streams = sflog.load(bundle).streams
    truth = streams.get("truth")
    estimate = _signals(streams.get("posvel"), streams.get("attitude"))
    used = _signals(truth, truth) if truth is not None and len(truth) else estimate

    checks = []
    values = [v for _, v in list(used.values()) + list(estimate.values())]
    finite = bool(values) and all(np.isfinite(v).all() for v in values)
    checks.append(_check("finite", finite))
    if "height" in used:
        t, h = used["height"]
        checks.append(_check("took_off", np.nanmax(h) > LIFTOFF_HEIGHT_M, float(np.nanmax(h)), "m"))
        checks.append(_check("landed", abs(h[-1]) < LANDED_HEIGHT_M, float(h[-1]), "m"))

    for c in exp["criteria"]:
        value = None
        if c["signal"] in used:
            t, v = used[c["signal"]]
            base = starts[c["step"] - 1]
            window = v[(t >= base + c["from"]) & (t <= base + c["to"])]
            if len(window) and np.isfinite(window).all():
                value = float(getattr(np, c["stat"])(window))
        checks.append({**c, "key": "criterion", "value": value, "unit": SIGNALS[c["signal"]],
                       "ok": value is not None and c["min"] <= value <= c["max"]})

    curves = _curves(used, estimate)
    return {"ok": all(c["ok"] for c in checks), "checks": checks, "curves": curves,
            "source": "truth" if used is not estimate else "estimate", "text": _text_log(streams)}


def _curves(used: Dict[str, tuple], estimate: Dict[str, tuple]) -> dict:
    import numpy as np
    curves: dict = {}
    for name, source in (("used", used), ("estimate", estimate)):
        for signal, (t, v) in source.items():
            k = max(1, len(t) // CURVE_POINTS)
            curves.setdefault(signal, {})[name] = {
                "t": [round(float(a), 3) for a in t[::k]],
                "v": [round(float(b), 4) if np.isfinite(b) else None for b in v[::k]]}
    return curves


AIRBORNE = (4, 5, 6, 7)         # TAKEOFF, FLYING, LANDING, FLIP of flight_state.hpp
LOW_BATTERY_V = 3.4             # LOW_BATTERY_THRESHOLD_V of power_monitor.hpp


def describe(bundle: Path) -> dict:
    """What a recording of the real vehicle holds: curves and the main values. There
    is no verdict, because nobody said what the flight should have been.
    実機の記録に入っているもの: 波形と主な値。どう飛ぶべきだったかは決めていないので、合否はない。"""
    import numpy as np
    import sflog

    log = sflog.load(bundle)
    streams = log.streams
    _unwrap(streams)
    signals = _signals(streams.get("posvel"), streams.get("attitude"))
    if not signals:
        return {"ok": False, "checks": [], "curves": {}, "source": "estimate", "text": _text_log(streams), "starts": [0.0], "flew": False}
    start, end = float(min(t[0] for t, _ in signals.values())), float(max(t[-1] for t, _ in signals.values()))
    states = streams.get("flight_phase")
    if states is None or not len(states):
        states = streams.get("status")
    took_off, landed = None, None
    if states is not None and len(states):
        up = states["timestamp_us"].to_numpy()[np.isin(states["flight_state"].to_numpy(), AIRBORNE)] * 1e-6
        if len(up):
            took_off, landed = float(up[0]), float(up[-1])
    flew = took_off is not None
    window = (took_off, landed) if flew else (start, end)

    def top(signal: str) -> Optional[float]:
        t, v = signals.get(signal, (np.array([]), np.array([])))
        v = v[(t >= window[0]) & (t <= window[1])]
        return float(np.nanmax(v)) if len(v) and np.isfinite(v).any() else None
    checks = [_check("finite", all(np.isfinite(v).all() for _, v in signals.values())), _check("f_time" if flew else "f_length", True, window[1] - window[0] if window[1] >= window[0] else None, "s")]
    checks += [_check("f_" + s, True, top(s), u) for s, u in (("height", "m"), ("drift", "m"), ("tilt", "deg"), ("speed", "m/s")) if flew or s == "tilt"]
    status = streams.get("status")
    if status is not None and len(status):
        v = status["voltage"].to_numpy()
        checks.append(_check("f_battery", np.nanmin(v) >= LOW_BATTERY_V, float(np.nanmin(v)), "V"))
    checks.append(_check("f_lost", True, _lost(streams.get("posvel")), "%"))
    return {"ok": checks[0]["ok"], "checks": checks, "curves": _curves(signals, {}), "source": "estimate", "text": _text_log(streams),
            "starts": [took_off if flew else start], "flew": flew,
            "in_air_at_start": flew and took_off - start < 0.2}


def _unwrap(streams) -> None:
    """The vehicle's clock counts microseconds in 32 bits and starts again after 71.6 minutes
    機体の時計は 32 ビットのマイクロ秒で、71.6 分で 0 に戻る"""
    import numpy as np
    first = next((int(streams[s]["timestamp_us"].iloc[0]) for s in ("posvel", "attitude") if s in streams and len(streams[s])), None)
    for name, rows in streams.items():
        if first is None or "timestamp_us" not in rows:
            continue
        t = rows["timestamp_us"].to_numpy().astype(np.int64)
        again = t < first - 2 ** 31
        if again.any():
            rows = rows.assign(timestamp_us=np.where(again, t + 2 ** 32, t))
            streams[name] = rows.sort_values("timestamp_us", kind="stable").reset_index(drop=True)


def _lost(posvel) -> Optional[float]:
    """Share of packets that never came, from their 16-bit numbers. One that came late is not lost.
    届かなかったパケットの割合。16 ビットの番号から求める。遅れて届いたものは数えない。"""
    import numpy as np
    if posvel is None or "seq" not in posvel or not len(posvel):
        return None
    n = posvel["seq"].to_numpy().astype(np.int64) // 8
    step = (np.diff(n) + 2 ** 15) % 2 ** 16 - 2 ** 15
    n = np.unique(np.concatenate([[0], np.cumsum(step)]))
    return 100 * (1 - len(n) / float(n[-1] - n[0] + 1))


def _text_log(streams) -> List[str]:
    """What the firmware printed, with the vehicle's clock
    ファームウェアが出したログの行（機体の時刻つき）"""
    log = streams.get("text_log")
    if log is None:
        return []
    return [f"[{t * 1e-6:7.3f}] {line}" for t, line in zip(log["timestamp_us"], log["text"])]
