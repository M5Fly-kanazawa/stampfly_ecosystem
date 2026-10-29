"""
field_map.py -- THE ONE PLACE to edit field names of the new attitude-loop log stream.
field_map.py -- 新しい姿勢ループ用ログストリームの項目名を変更する「唯一の場所」。

The stream (400 or 200 Hz, per axis) is being added to the firmware by another
person and its names are NOT final. When they are fixed, edit ONLY this file.
ストリームは別の人がファームに追加中で、名前は未確定。確定したらこのファイル
だけを編集する。

Each logical signal maps to a LIST of candidate column names; the first candidate
that exists in the log wins. "{axis}" is replaced by "roll" / "pitch".
各論理信号は候補列名のリストに対応し、ログに存在する最初の候補が使われる。
"{axis}" は "roll" / "pitch" に置換される。
"""

# ---------------------------------------------------------------------------
# >>> EDIT HERE / ここを編集 <<<
# ---------------------------------------------------------------------------

# Where the stream lives / ストリームの在り処
# Real names fixed 2026-10-29 (protocol/spec/flight_log.yaml `attitude_loop`, AttitudeLoop200 0x4E).
# 名前は 2026-10-29 に確定（flight_log.yaml の attitude_loop）。
STREAM_SOURCES = {
    "bundle_stream_names": ["attitude_loop"],   # attitude_loop.csv in .sflog.zip
    "jsonl_ids": ["attitude_loop"],             # "id" value in legacy .jsonl (unverified / 未確認)
}

# Time column candidates (microseconds) / 時刻列の候補（マイクロ秒）
TIME_COLUMNS = ["timestamp_us", "ts"]

# Logical signal -> candidate column names (per axis). Units noted for the plots.
# 論理信号 -> 列名候補（軸ごと）。単位は図用のメモ。
FIELD_MAP = {
    "setpoint":     ["att_sp_{axis}"],     # [rad] attitude setpoint actually used (after trim + test signal) / 実際に使われた姿勢目標
    "tilt":         ["tilt_{axis}"],       # [rad] estimator tilt / 推定器の傾き
    "att_p":        ["att_p_{axis}"],      # [rad/s] attitude PID P term / 姿勢PID P項
    "att_i":        ["att_i_{axis}"],      # [rad/s] attitude PID I term / 姿勢PID I項
    "att_d":        ["att_d_{axis}"],      # [rad/s] attitude PID D term / 姿勢PID D項
    "rate_sp":      ["att_out_{axis}"],    # [rad/s] attitude PID output = rate setpoint / 姿勢PID出力=レート目標
    "rate_i":       ["rate_i_{axis}"],     # [Nm] rate PID I term / レートPID I項
    "rate_out_pre": ["rate_pre_{axis}"],   # [Nm] rate PID output before clamp / クランプ前出力
    "rate_out_post":["rate_out_{axis}"],   # [Nm] rate PID output after clamp / クランプ後出力
    "excitation":   ["tilt_excite"],       # [rad] excitation value (ONE column; axis given by excite_axis) / 加振値（1列。軸は excite_axis）
}

# The real stream stores each flag as its own 0/1 column; attlib packs them into the
# logical "clamp_flags" integer using these bit positions (same order as data_types.hpp
# trace_flag bits 0-3 per axis).
# 実ストリームは各旗を 0/1 の別列で持つ。attlib が下のビット位置で整数 "clamp_flags" にまとめる
# （data_types.hpp の trace_flag の軸ごと bit0-3 と同順）。
FLAG_COLUMNS = {
    0: "att_out_sat_{axis}",    # attitude PID output clamp active / 姿勢PID出力クランプ作動
    1: "att_i_lim_{axis}",      # attitude integrator held/clamped / 姿勢積分器が抑制
    2: "rate_out_sat_{axis}",   # rate PID output clamp active / レートPID出力クランプ作動
    3: "rate_i_lim_{axis}",     # rate integrator held/clamped / レート積分器が抑制
}
CLAMP_BITS = {
    0: "att output saturated",
    1: "att integrator limited",
    2: "rate output saturated",
    3: "rate integrator limited",
}
# Global (not per-axis) columns / 軸に依らない列
GLOBAL_COLUMNS = ["excite_active", "excite_axis", "integration_held", "excite_stop_reason"]

AXES = ("roll", "pitch")
