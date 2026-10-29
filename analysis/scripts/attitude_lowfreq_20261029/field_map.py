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
STREAM_SOURCES = {
    "bundle_stream_names": ["att_loop", "attitude_loop", "loop_signals"],  # {name}.csv in .sflog.zip  (guess / 仮)
    "jsonl_ids": ["att_loop", "attitude_loop", "loop_signals"],            # "id" value in legacy .jsonl (guess / 仮)
}

# Time column candidates (microseconds) / 時刻列の候補（マイクロ秒）
TIME_COLUMNS = ["timestamp_us", "ts"]

# Logical signal -> candidate column names (per axis). Units noted for the plots.
# 論理信号 -> 列名候補（軸ごと）。単位は図用のメモ。
FIELD_MAP = {
    "setpoint":     ["att_{axis}_sp", "{axis}_sp", "{axis}_setpoint"],        # [rad] attitude setpoint actually used (after trim + test signal) / 実際に使われた姿勢目標
    "tilt":         ["att_{axis}_meas", "{axis}_est", "{axis}_tilt"],         # [rad] estimator tilt / 推定器の傾き
    "att_p":        ["att_{axis}_p", "{axis}_att_p"],                         # attitude PID P term / 姿勢PID P項
    "att_i":        ["att_{axis}_i", "{axis}_att_i"],                         # attitude PID I term / 姿勢PID I項
    "att_d":        ["att_{axis}_d", "{axis}_att_d"],                         # attitude PID D term / 姿勢PID D項
    "rate_sp":      ["att_{axis}_out", "rate_{axis}_sp", "{axis}_rate_sp"],   # [rad/s] attitude PID output = rate setpoint / 姿勢PID出力=レート目標
    "rate_i":       ["rate_{axis}_i", "{axis}_rate_i"],                       # rate PID I term / レートPID I項
    "rate_out_pre": ["rate_{axis}_out_pre", "{axis}_rate_out_pre"],           # rate PID output before clamp / クランプ前出力
    "rate_out_post":["rate_{axis}_out", "rate_{axis}_out_post"],              # rate PID output after clamp / クランプ後出力
    "clamp_flags":  ["{axis}_clamp", "clamp_{axis}", "{axis}_clamp_flags"],   # integer bit field / 整数ビット列
    "excitation":   ["{axis}_exc", "exc_{axis}", "{axis}_excitation"],        # [rad] excitation (test signal) value / 加振値
}

# Bit meaning of clamp_flags (PLACEHOLDER: confirm with the firmware author).
# clamp_flags の各ビットの意味（仮置き: ファーム担当者に確認すること）。
CLAMP_BITS = {
    0: "att output (rate_sp) clamped",
    1: "att I-term clamped (anti-windup)",
    2: "rate output clamped (saturation)",
    3: "rate I-term clamped (anti-windup)",
    4: "setpoint (tilt limit) clamped",
}

AXES = ("roll", "pitch")
