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

    curves = {}
    for name, source in (("used", used), ("estimate", estimate)):
        for signal, (t, v) in source.items():
            k = max(1, len(t) // CURVE_POINTS)
            curves.setdefault(signal, {})[name] = {
                "t": [round(float(a), 3) for a in t[::k]],
                "v": [round(float(b), 4) if np.isfinite(b) else None for b in v[::k]]}
    return {"ok": all(c["ok"] for c in checks), "checks": checks, "curves": curves,
            "source": "truth" if used is not estimate else "estimate", "text": _text_log(streams)}


def _text_log(streams) -> List[str]:
    """What the firmware printed, with the vehicle's clock
    ファームウェアが出したログの行（機体の時刻つき）"""
    log = streams.get("text_log")
    if log is None:
        return []
    return [f"[{t * 1e-6:7.3f}] {line}" for t, line in zip(log["timestamp_us"], log["text"])]
