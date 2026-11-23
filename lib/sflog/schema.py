"""
GENERATED FILE - do not edit; run protocol/tools/gen_flight_log.py
生成ファイル - 手で編集しないこと。protocol/tools/gen_flight_log.py を実行して再生成する。

StampFly flight-log v1 schema constants.
StampFly フライトログ v1 形式のスキーマ定数。

Source of truth / 基準: protocol/spec/flight_log.yaml
"""

FORMAT = 'stampfly-flight-log'
VERSION = 1

# Stream name -> {file, source, nominal_rate_hz, required, columns}.
# columns is a tuple of (name, type, unit); the fuller per-column
# metadata (description in both languages) lives in _COLUMN_META
# below and is exposed through schema_for().
# ストリーム名 -> {file, source, nominal_rate_hz, required, columns}。
# columns は (name, type, unit) のタプル。説明文（日英）を含む
# より詳細な列メタデータは下の _COLUMN_META にあり、schema_for()
# 経由で取得する。
STREAMS = {   'imu': {   'file': 'imu.csv',
               'source': 'IMU+ESKF (0x40)',
               'nominal_rate_hz': 400,
               'required': True,
               'columns': (   ('timestamp_us', 'int', 'us'),
                              ('seq', 'int', 'n/a'),
                              ('gyro_x', 'float', 'rad/s'),
                              ('gyro_y', 'float', 'rad/s'),
                              ('gyro_z', 'float', 'rad/s'),
                              ('accel_x', 'float', 'm/s^2'),
                              ('accel_y', 'float', 'm/s^2'),
                              ('accel_z', 'float', 'm/s^2'),
                              ('gyro_raw_x', 'float', 'rad/s'),
                              ('gyro_raw_y', 'float', 'rad/s'),
                              ('gyro_raw_z', 'float', 'rad/s'),
                              ('accel_raw_x', 'float', 'm/s^2'),
                              ('accel_raw_y', 'float', 'm/s^2'),
                              ('accel_raw_z', 'float', 'm/s^2'))},
    'attitude': {   'file': 'attitude.csv',
                    'source': 'IMU+ESKF (0x40)',
                    'nominal_rate_hz': 400,
                    'required': False,
                    'columns': (   ('timestamp_us', 'int', 'us'),
                                   ('seq', 'int', 'n/a'),
                                   ('quat_w', 'float', 'unitless'),
                                   ('quat_x', 'float', 'unitless'),
                                   ('quat_y', 'float', 'unitless'),
                                   ('quat_z', 'float', 'unitless'),
                                   ('gyro_bias_x', 'float', 'rad/s'),
                                   ('gyro_bias_y', 'float', 'rad/s'),
                                   ('gyro_bias_z', 'float', 'rad/s'),
                                   ('accel_bias_x', 'float', 'm/s^2'),
                                   ('accel_bias_y', 'float', 'm/s^2'),
                                   ('accel_bias_z', 'float', 'm/s^2'))},
    'posvel': {   'file': 'posvel.csv',
                  'source': 'PosVel (0x41)',
                  'nominal_rate_hz': 400,
                  'required': False,
                  'columns': (   ('timestamp_us', 'int', 'us'),
                                 ('seq', 'int', 'n/a'),
                                 ('pos_x', 'float', 'm'),
                                 ('pos_y', 'float', 'm'),
                                 ('pos_z', 'float', 'm'),
                                 ('vel_x', 'float', 'm/s'),
                                 ('vel_y', 'float', 'm/s'),
                                 ('vel_z', 'float', 'm/s'))},
    'rate_ref': {   'file': 'rate_ref.csv',
                    'source': 'RateRef (unified packet 0x50 fixed part)',
                    'nominal_rate_hz': 400,
                    'required': False,
                    'columns': (   ('timestamp_us', 'int', 'us'),
                                   ('seq', 'int', 'n/a'),
                                   ('rate_ref_roll', 'float', 'rad/s'),
                                   ('rate_ref_pitch', 'float', 'rad/s'),
                                   ('rate_ref_yaw', 'float', 'rad/s'))},
    'motor': {   'file': 'motor.csv',
                 'source': 'Duty400 (0x4A)',
                 'nominal_rate_hz': 400,
                 'required': False,
                 'columns': (   ('timestamp_us', 'int', 'us'),
                                ('seq', 'int', 'n/a'),
                                ('duty_FR', 'float', '0..1'),
                                ('duty_RR', 'float', '0..1'),
                                ('duty_RL', 'float', '0..1'),
                                ('duty_FL', 'float', '0..1'))},
    'ctrl_output': {   'file': 'ctrl_output.csv',
                       'source': 'ControlOutput400 (0x4B)',
                       'nominal_rate_hz': 400,
                       'required': False,
                       'columns': (   ('timestamp_us', 'int', 'us'),
                                      ('seq', 'int', 'n/a'),
                                      ('thrust', 'float', 'N'),
                                      ('torque_roll', 'float', 'N*m'),
                                      ('torque_pitch', 'float', 'N*m'),
                                      ('torque_yaw', 'float', 'N*m'))},
    'flight_phase': {   'file': 'flight_phase.csv',
                        'source': 'FlightPhase400 (0x4C)',
                        'nominal_rate_hz': 400,
                        'required': False,
                        'columns': (   ('timestamp_us', 'int', 'us'),
                                       ('seq', 'int', 'n/a'),
                                       ('flight_state', 'int', 'enum'),
                                       ('flip_phase', 'int', 'enum'),
                                       ('flip_result', 'int', 'enum'),
                                       ('flip_phi', 'float', 'rad'))},
    'flight_flags': {   'file': 'flight_flags.csv',
                        'source': 'FlightFlags (0x4D)',
                        'nominal_rate_hz': 50,
                        'required': False,
                        'columns': (   ('timestamp_us', 'int', 'us'),
                                       ('pilot_arm', 'int', '0/1'),
                                       ('pilot_flip', 'int', '0/1'),
                                       ('flip_ready', 'int', '0/1'),
                                       ('flip_block_reason', 'int', 'enum'),
                                       ('arm_block', 'int', 'enum'),
                                       ('attitude_mismatch', 'int', '0/1'),
                                       ('attitude_verified', 'int', '0/1'))},
    'tof_silence': {   'file': 'tof_silence.csv',
                       'source': 'ToFSilence (0x4E)',
                       'nominal_rate_hz': 50,
                       'required': False,
                       'columns': (   ('timestamp_us', 'int', 'us'),
                                      ('vertical_velocity_up', 'float', 'm/s'),
                                      ('vertical_rise_m', 'float', 'm'),
                                      ('descent_thrust_ratio', 'float', '-'),
                                      ('tof_silent', 'int', '0/1'),
                                      ('tof_reason', 'int', 'enum'),
                                      ('tof_altitude_reliable', 'int', '0/1'),
                                      ('tof_invalid_stuck', 'int', '0/1'),
                                      ('tof_status_stale', 'int', '0/1'),
                                      ('mode_block', 'int', 'enum'))},
    'pilot': {   'file': 'pilot.csv',
                 'source': 'Control (0x42)',
                 'nominal_rate_hz': 50,
                 'required': False,
                 'columns': (   ('timestamp_us', 'int', 'us'),
                                ('throttle', 'float', '0..1'),
                                ('roll', 'float', '-1..1'),
                                ('pitch', 'float', '-1..1'),
                                ('yaw', 'float', '-1..1'))},
    'ctrl_ref': {   'file': 'ctrl_ref.csv',
                    'source': 'CtrlRef (0x48)',
                    'nominal_rate_hz': 50,
                    'required': False,
                    'columns': (   ('timestamp_us', 'int', 'us'),
                                   ('flight_mode', 'int', 'enum'),
                                   ('angle_ref_roll', 'float', 'rad'),
                                   ('angle_ref_pitch', 'float', 'rad'),
                                   ('total_thrust', 'float', 'N'),
                                   ('duty_FR', 'float', '0..1'),
                                   ('duty_RR', 'float', '0..1'),
                                   ('duty_RL', 'float', '0..1'),
                                   ('duty_FL', 'float', '0..1'),
                                   ('alt_setpoint', 'float', 'm'),
                                   ('alt_vel_target', 'float', 'm/s'),
                                   ('climb_rate_cmd', 'float', 'm/s'),
                                   ('pos_setpoint_x', 'float', 'm'),
                                   ('pos_setpoint_y', 'float', 'm'),
                                   ('thrust_excitation_state', 'int', 'bitfield'),
                                   (   'thrust_excitation_amplitude',
                                       'int',
                                       '1/1000 of the hover thrust'))},
    'baro': {   'file': 'baro.csv',
                'source': 'Baro (0x45)',
                'nominal_rate_hz': 50,
                'required': False,
                'columns': (   ('timestamp_us', 'int', 'us'),
                               ('altitude', 'float', 'm'),
                               ('pressure', 'float', 'Pa'))},
    'baro_height': {   'file': 'baro_height.csv',
                       'source': 'BaroHeight (0x52)',
                       'nominal_rate_hz': 50,
                       'required': False,
                       'columns': (   ('timestamp_us', 'int', 'us'),
                                      ('height', 'float', 'm'),
                                      ('offset', 'float', 'm'),
                                      ('valid', 'int', '0/1'),
                                      ('learned', 'int', '0/1'),
                                      ('offset_age', 'float', 's'))},
    'tof_sample': {   'file': 'tof_sample.csv',
                      'source': 'ToFSample (0x53)',
                      'nominal_rate_hz': 30,
                      'required': False,
                      'columns': (   ('timestamp_us', 'int', 'us'),
                                     ('ready_us', 'int', 'us'),
                                     ('processing_us', 'int', 'us'),
                                     ('stream_count', 'int', 'count'),
                                     ('edge_wait_us', 'int', 'us'),
                                     ('irq_count', 'int', 'count'),
                                     ('woke_by_irq', 'int', 'bool'),
                                     ('range_status', 'int', 'enum'),
                                     ('signal_rate', 'float', 'Mcps'),
                                     ('ambient_rate', 'float', 'Mcps'),
                                     ('prev_clear_us', 'int', 'us'))},
    'tof_bottom': {   'file': 'tof_bottom.csv',
                      'source': 'ToF bottom (0x44)',
                      'nominal_rate_hz': 30,
                      'required': False,
                      'columns': (   ('timestamp_us', 'int', 'us'),
                                     ('distance', 'float', 'm'),
                                     ('status', 'int', 'enum'))},
    'tof_front': {   'file': 'tof_front.csv',
                     'source': 'ToF front (0x47)',
                     'nominal_rate_hz': 30,
                     'required': False,
                     'columns': (   ('timestamp_us', 'int', 'us'),
                                    ('distance', 'float', 'm'),
                                    ('status', 'int', 'enum'))},
    'flow': {   'file': 'flow.csv',
                'source': 'Flow (0x43)',
                'nominal_rate_hz': 100,
                'required': False,
                'columns': (   ('timestamp_us', 'int', 'us'),
                               ('dx', 'int', 'counts'),
                               ('dy', 'int', 'counts'),
                               ('quality', 'int', '0..255'))},
    'mag': {   'file': 'mag.csv',
               'source': 'Mag (0x46)',
               'nominal_rate_hz': 25,
               'required': False,
               'columns': (   ('timestamp_us', 'int', 'us'),
                              ('x', 'float', 'uT'),
                              ('y', 'float', 'uT'),
                              ('z', 'float', 'uT'))},
    'status': {   'file': 'status.csv',
                  'source': 'Status (0x4F)',
                  'nominal_rate_hz': 1,
                  'required': False,
                  'columns': (   ('timestamp_us', 'int', 'us'),
                                 ('uptime_ms', 'int', 'ms'),
                                 ('voltage', 'float', 'V'),
                                 ('current_ma', 'float', 'mA'),
                                 ('flight_state', 'int', 'enum'),
                                 ('sensor_health', 'int', 'bitmask'),
                                 ('eskf_status', 'int', 'bitmask'),
                                 ('reset_reason', 'int', 'enum'),
                                 ('pid_roll_kp', 'float', 'unitless (gain)'),
                                 ('pid_roll_ti', 'float', 's'),
                                 ('pid_roll_td', 'float', 's'),
                                 ('pid_pitch_kp', 'float', 'unitless (gain)'),
                                 ('pid_pitch_ti', 'float', 's'),
                                 ('pid_pitch_td', 'float', 's'),
                                 ('pid_yaw_kp', 'float', 'unitless (gain)'),
                                 ('pid_yaw_ti', 'float', 's'),
                                 ('pid_yaw_td', 'float', 's'))},
    'tof_diagnostics': {   'file': 'tof_diagnostics.csv',
                           'source': 'Status v4 (0x4F, 224 B)',
                           'nominal_rate_hz': 1,
                           'required': False,
                           'columns': (   ('timestamp_us', 'int', 'us'),
                                          ('bottom_range_status', 'int', 'enum'),
                                          ('bottom_signal_rate', 'float', 'Mcps'),
                                          ('bottom_ambient_rate', 'float', 'Mcps'),
                                          ('bottom_sigma_mm', 'float', 'mm'),
                                          ('front_range_status', 'int', 'enum'),
                                          ('front_signal_rate', 'float', 'Mcps'),
                                          ('front_ambient_rate', 'float', 'Mcps'),
                                          ('front_sigma_mm', 'float', 'mm'))},
    'loop_timing': {   'file': 'loop_timing.csv',
                       'source': 'Status v4 (0x4F, 224 B)',
                       'nominal_rate_hz': 1,
                       'required': False,
                       'columns': (   ('timestamp_us', 'int', 'us'),
                                      ('imu_cycles', 'int', 'count'),
                                      ('imu_period_max_us', 'int', 'us'),
                                      ('imu_late_count', 'int', 'count'),
                                      ('imu_busy_max_us', 'int', 'us'),
                                      ('imu_over_budget_count', 'int', 'count'),
                                      ('imu_last_late_us', 'int', 'us'),
                                      ('imu_armed_cycles', 'int', 'count'),
                                      ('imu_armed_period_max_us', 'int', 'us'),
                                      ('imu_armed_late_count', 'int', 'count'),
                                      ('imu_armed_busy_max_us', 'int', 'us'),
                                      ('imu_armed_over_budget_count', 'int', 'count'),
                                      ('control_cycles', 'int', 'count'),
                                      ('control_period_max_us', 'int', 'us'),
                                      ('control_late_count', 'int', 'count'),
                                      ('control_busy_max_us', 'int', 'us'),
                                      ('control_over_budget_count', 'int', 'count'),
                                      ('control_last_late_us', 'int', 'us'),
                                      ('control_armed_cycles', 'int', 'count'),
                                      ('control_armed_period_max_us', 'int', 'us'),
                                      ('control_armed_late_count', 'int', 'count'),
                                      ('control_armed_busy_max_us', 'int', 'us'),
                                      (   'control_armed_over_budget_count',
                                          'int',
                                          'count'))},
    'nonfinite': {   'file': 'nonfinite.csv',
                     'source': 'Status v4 (0x4F, 224 B)',
                     'nominal_rate_hz': 1,
                     'required': False,
                     'columns': (   ('timestamp_us', 'int', 'us'),
                                    ('checked_cycles', 'int', 'count'),
                                    ('detected_cycles', 'int', 'count'),
                                    ('estimate_input', 'int', 'count'),
                                    ('setpoint_input', 'int', 'count'),
                                    ('control_reference', 'int', 'count'),
                                    ('control_output', 'int', 'count'),
                                    ('mixer_output', 'int', 'count'),
                                    ('motor_command', 'int', 'count'),
                                    ('first_us', 'int', 'us'),
                                    ('first_stage', 'int', 'enum'))},
    'link_health': {   'file': 'link_health.csv',
                       'source': 'Status v4 (0x4F, 224 B)',
                       'nominal_rate_hz': 1,
                       'required': False,
                       'columns': (   ('timestamp_us', 'int', 'us'),
                                      ('log_stream_overflow', 'int', 'count'),
                                      ('send_drops', 'int', 'count'),
                                      ('entry_drops', 'int', 'count'),
                                      ('text_dropped_lines', 'int', 'count'))},
    'text_log': {   'file': 'text_log.csv',
                    'source': 'TextLog (0x51)',
                    'nominal_rate_hz': None,
                    'required': False,
                    'columns': (   ('timestamp_us', 'int', 'us'),
                                   ('truncated', 'int', '0/1'),
                                   ('dropped_before', 'int', 'count'),
                                   ('text', 'str', 'text'))},
    'eskf_cov': {   'file': 'eskf_cov.csv',
                    'source': 'ESKF P-diag (0x49)',
                    'nominal_rate_hz': None,
                    'required': False,
                    'columns': (   ('timestamp_us', 'int', 'us'),
                                   ('p_pos_x', 'float', 'm^2'),
                                   ('p_pos_y', 'float', 'm^2'),
                                   ('p_pos_z', 'float', 'm^2'),
                                   ('p_vel_x', 'float', '(m/s)^2'),
                                   ('p_vel_y', 'float', '(m/s)^2'),
                                   ('p_vel_z', 'float', '(m/s)^2'),
                                   ('p_att_x', 'float', 'rad^2'),
                                   ('p_att_y', 'float', 'rad^2'),
                                   ('p_att_z', 'float', 'rad^2'),
                                   ('p_bg_x', 'float', '(rad/s)^2'),
                                   ('p_bg_y', 'float', '(rad/s)^2'),
                                   ('p_bg_z', 'float', '(rad/s)^2'),
                                   ('p_ba_x', 'float', '(m/s^2)^2'),
                                   ('p_ba_y', 'float', '(m/s^2)^2'),
                                   ('p_ba_z', 'float', '(m/s^2)^2'))},
    'truth': {   'file': 'truth.csv',
                 'source': 'sils/sim',
                 'nominal_rate_hz': None,
                 'required': False,
                 'columns': (   ('timestamp_us', 'int', 'us'),
                                ('pos_x', 'float', 'm'),
                                ('pos_y', 'float', 'm'),
                                ('pos_z', 'float', 'm'),
                                ('quat_w', 'float', 'unitless'),
                                ('quat_x', 'float', 'unitless'),
                                ('quat_y', 'float', 'unitless'),
                                ('quat_z', 'float', 'unitless'),
                                ('vel_x', 'float', 'm/s'),
                                ('vel_y', 'float', 'm/s'),
                                ('vel_z', 'float', 'm/s'),
                                ('rate_x', 'float', 'rad/s'),
                                ('rate_y', 'float', 'rad/s'),
                                ('rate_z', 'float', 'rad/s'))},
    'events': {   'file': 'events.csv',
                  'source': 'sils',
                  'nominal_rate_hz': None,
                  'required': False,
                  'columns': (   ('timestamp_us', 'int', 'us'),
                                 ('event', 'str', 'n/a'),
                                 ('value', 'str', 'n/a'))}}

# Stream name -> ordered list of column names (including timestamp_us).
# ストリーム名 -> 列名の順序付きリスト（timestamp_us を含む）。
COLUMN_NAMES = {
    name: [c[0] for c in info['columns']] for name, info in STREAMS.items()
}

# Trailing columns that a bundle from older firmware may lack (YAML `optional: true`):
# check.py does not report them as missing. stream name -> [column names].
# 旧ファームの一式に無いことがある末尾の列（YAML の `optional: true`）。check.py は欠落として
# 報告しない。ストリーム名 -> [列名]。
OPTIONAL_COLUMNS = {'ctrl_ref': ['thrust_excitation_state', 'thrust_excitation_amplitude']}

# Streams that MUST be present in every v1 bundle (only imu.csv today --
# every other stream is optional because not every firmware/scenario
# sends every packet type).
# 全ての v1 バンドルに必須のストリーム（現状 imu.csv のみ -- 他は全て
# 任意。ファーム/シナリオによって送らないパケット種別があるため）。
REQUIRED_STREAMS = ['imu']

# Required streams per capture source (meta.json `source`): the
# firmware's Data Stream always has imu.csv, the SILS emulator adds
# MuJoCo truth.csv, and a pure-physics simulator has ONLY truth.csv.
# check.py falls back to REQUIRED_STREAMS for an unknown source.
# 取得元（meta.json の `source`）ごとの必須ストリーム: 実機の Data
# Stream は常に imu.csv を持ち、SILS エミュレータはそれに MuJoCo の
# truth.csv を加え、純粋な物理シミュレータは truth.csv しか持たない。
# 未知の取得元は check.py が REQUIRED_STREAMS で検査する。
REQUIRED_STREAMS_BY_SOURCE = {'vehicle': ['imu'], 'sils': ['imu', 'truth'], 'sim': ['truth']}

# Streams that publish one row per CONTROL CYCLE, all sharing the
# 'seq' column as their true per-observation key -- their timestamp_us
# can legitimately repeat (a control cycle that did not get a new IMU
# sample reuses its timestamp; see each stream's timestamp_us/seq
# description above). Derived here as "declares a 'seq' column",
# so this list never drifts out of sync with the YAML.
# 制御周期ごとに1行発行するストリーム。真の観測識別子は 'seq' 列で
# あり、timestamp_us は正当に重複し得る（新しい IMU 標本を得られ
# なかった周期は時刻を再利用する。各ストリームの timestamp_us/seq
# の説明を参照）。"'seq' 列を持つ" として導出するため、YAML との
# 乖離が起こらない。
LOCKSTEP_STREAMS = ['imu', 'attitude', 'posvel', 'rate_ref', 'motor', 'ctrl_output', 'flight_phase']

# Full per-column metadata (name/type/unit/description in both
# languages). Keyed by stream name; used by schema_for() to build the
# schema.json that travels inside a bundle.
# 列ごとの完全なメタデータ（名前・型・単位・日英の説明）。
# ストリーム名で引く。schema_for() がバンドル同梱の schema.json を
# 作るのに使う。
_COLUMN_META = {   'imu': [   {   'name': 'timestamp_us',
                   'type': 'int',
                   'unit': 'us',
                   'description_ja': '機体起動基準のマイクロ秒タイムスタンプ（SILS は仮想時計）。 制御周期が新しい IMU '
                                     '標本を得られなかった周期では、前の IMU '
                                     '標本と同じ値が連続する（実機で観測済み。行の一意な識別には `seq` を使うこと）。',
                   'description_en': 'Vehicle boot-relative microsecond timestamp '
                                     '(SILS: virtual clock). Repeats the previous '
                                     "cycle's value when a control cycle did not "
                                     'receive a new IMU sample (observed on real '
                                     'hardware -- use `seq` to uniquely identify a '
                                     'row).'},
               {   'name': 'seq',
                   'type': 'int',
                   'unit': 'n/a',
                   'description_ja': '制御周期の通し番号。実機取得では統合パケット 0x50 のヘッダ '
                                     'sequence（16bit、巻き戻りを取得側で展開）× 8 + パケット内 '
                                     'インデックス。SILS では制御周期カウンタ。旧 JSONL からの変換 では、imu '
                                     'ストリームの (timestamp_us, 同一時刻内の出現順) に 対応付けた imu '
                                     '側の行番号を使う。対応が取れない行は空欄。',
                   'description_en': 'Control-cycle sequential number. For a real '
                                     'vehicle capture: the unified packet (0x50) '
                                     'header sequence (16-bit, unwrapped by the '
                                     'capture tool) x 8 + the in-packet sub-index. For '
                                     'SILS: the control-cycle counter. When converted '
                                     "from legacy JSONL: the imu stream's row number, "
                                     'matched by (timestamp_us, occurrence order '
                                     'within that timestamp). Empty when no match is '
                                     'found.'},
               {   'name': 'gyro_x',
                   'type': 'float',
                   'unit': 'rad/s',
                   'description_ja': '推定器入力の角速度 X（機体座標系、フィルタ後）。',
                   'description_en': 'Estimator-input angular rate X (body frame, '
                                     'post-filter).'},
               {   'name': 'gyro_y',
                   'type': 'float',
                   'unit': 'rad/s',
                   'description_ja': '推定器入力の角速度 Y（機体座標系、フィルタ後）。',
                   'description_en': 'Estimator-input angular rate Y (body frame, '
                                     'post-filter).'},
               {   'name': 'gyro_z',
                   'type': 'float',
                   'unit': 'rad/s',
                   'description_ja': '推定器入力の角速度 Z（機体座標系、フィルタ後）。',
                   'description_en': 'Estimator-input angular rate Z (body frame, '
                                     'post-filter).'},
               {   'name': 'accel_x',
                   'type': 'float',
                   'unit': 'm/s^2',
                   'description_ja': '推定器入力の加速度 X（機体座標系、フィルタ後）。',
                   'description_en': 'Estimator-input acceleration X (body frame, '
                                     'post-filter).'},
               {   'name': 'accel_y',
                   'type': 'float',
                   'unit': 'm/s^2',
                   'description_ja': '推定器入力の加速度 Y（機体座標系、フィルタ後）。',
                   'description_en': 'Estimator-input acceleration Y (body frame, '
                                     'post-filter).'},
               {   'name': 'accel_z',
                   'type': 'float',
                   'unit': 'm/s^2',
                   'description_ja': '推定器入力の加速度 Z（機体座標系、フィルタ後）。',
                   'description_en': 'Estimator-input acceleration Z (body frame, '
                                     'post-filter).'},
               {   'name': 'gyro_raw_x',
                   'type': 'float',
                   'unit': 'rad/s',
                   'description_ja': 'フィルタ前の生角速度 X。vehicle ファームは IMU 側 LPF を持たない ため '
                                     'raw == filtered（電文互換のため両方送っている）。',
                   'description_en': 'Pre-filter raw angular rate X. firmware/vehicle '
                                     'has no IMU-side LPF, so raw == filtered here '
                                     '(sent for wire compatibility with firmware that '
                                     'does filter).'},
               {   'name': 'gyro_raw_y',
                   'type': 'float',
                   'unit': 'rad/s',
                   'description_ja': 'フィルタ前の生角速度 Y（vehicle では gyro_y と同値）。',
                   'description_en': 'Pre-filter raw angular rate Y (equals gyro_y on '
                                     'vehicle).'},
               {   'name': 'gyro_raw_z',
                   'type': 'float',
                   'unit': 'rad/s',
                   'description_ja': 'フィルタ前の生角速度 Z（vehicle では gyro_z と同値）。',
                   'description_en': 'Pre-filter raw angular rate Z (equals gyro_z on '
                                     'vehicle).'},
               {   'name': 'accel_raw_x',
                   'type': 'float',
                   'unit': 'm/s^2',
                   'description_ja': 'フィルタ前の生加速度 X（vehicle では accel_x と同値）。',
                   'description_en': 'Pre-filter raw acceleration X (equals accel_x on '
                                     'vehicle).'},
               {   'name': 'accel_raw_y',
                   'type': 'float',
                   'unit': 'm/s^2',
                   'description_ja': 'フィルタ前の生加速度 Y（vehicle では accel_y と同値）。',
                   'description_en': 'Pre-filter raw acceleration Y (equals accel_y on '
                                     'vehicle).'},
               {   'name': 'accel_raw_z',
                   'type': 'float',
                   'unit': 'm/s^2',
                   'description_ja': 'フィルタ前の生加速度 Z（vehicle では accel_z と同値）。',
                   'description_en': 'Pre-filter raw acceleration Z (equals accel_z on '
                                     'vehicle).'}],
    'attitude': [   {   'name': 'timestamp_us',
                        'type': 'int',
                        'unit': 'us',
                        'description_ja': '機体起動基準のマイクロ秒タイムスタンプ。imu.csv と同一パケット '
                                          '由来なので、同じ行番号の imu.csv と同じ値になる。制御周期が 新しい IMU '
                                          '標本を得られなかった周期では、前の IMU 標本と同じ '
                                          '値が連続する（実機で観測済み。行の一意な識別には `seq` を 使うこと）。',
                        'description_en': 'Vehicle boot-relative microsecond '
                                          'timestamp. Comes from the same packet as '
                                          'imu.csv, so the value matches imu.csv at '
                                          'the same row index. Repeats the previous '
                                          "cycle's value when a control cycle did not "
                                          'receive a new IMU sample (observed on real '
                                          'hardware -- use `seq` to uniquely identify '
                                          'a row).'},
                    {   'name': 'seq',
                        'type': 'int',
                        'unit': 'n/a',
                        'description_ja': '制御周期の通し番号。実機取得では統合パケット 0x50 のヘッダ '
                                          'sequence（16bit、巻き戻りを取得側で展開）× 8 + パケット内 '
                                          'インデックス。SILS では制御周期カウンタ。旧 JSONL からの変換 では、imu '
                                          'ストリームの (timestamp_us, 同一時刻内の出現順) に 対応付けた '
                                          'imu 側の行番号を使う。対応が取れない行は空欄。',
                        'description_en': 'Control-cycle sequential number. For a real '
                                          'vehicle capture: the unified packet (0x50) '
                                          'header sequence (16-bit, unwrapped by the '
                                          'capture tool) x 8 + the in-packet '
                                          'sub-index. For SILS: the control-cycle '
                                          'counter. When converted from legacy JSONL: '
                                          "the imu stream's row number, matched by "
                                          '(timestamp_us, occurrence order within that '
                                          'timestamp). Empty when no match is found.'},
                    {   'name': 'quat_w',
                        'type': 'float',
                        'unit': 'unitless',
                        'description_ja': '姿勢推定クォータニオンの実部 w（機体座標系）。',
                        'description_en': 'Attitude estimate quaternion real part w '
                                          '(body frame).'},
                    {   'name': 'quat_x',
                        'type': 'float',
                        'unit': 'unitless',
                        'description_ja': '姿勢推定クォータニオンの虚部 x。',
                        'description_en': 'Attitude estimate quaternion imaginary part '
                                          'x.'},
                    {   'name': 'quat_y',
                        'type': 'float',
                        'unit': 'unitless',
                        'description_ja': '姿勢推定クォータニオンの虚部 y。',
                        'description_en': 'Attitude estimate quaternion imaginary part '
                                          'y.'},
                    {   'name': 'quat_z',
                        'type': 'float',
                        'unit': 'unitless',
                        'description_ja': '姿勢推定クォータニオンの虚部 z。',
                        'description_en': 'Attitude estimate quaternion imaginary part '
                                          'z.'},
                    {   'name': 'gyro_bias_x',
                        'type': 'float',
                        'unit': 'rad/s',
                        'description_ja': 'ESKF が推定したジャイロバイアス X。',
                        'description_en': 'ESKF-estimated gyro bias X.'},
                    {   'name': 'gyro_bias_y',
                        'type': 'float',
                        'unit': 'rad/s',
                        'description_ja': 'ESKF が推定したジャイロバイアス Y。',
                        'description_en': 'ESKF-estimated gyro bias Y.'},
                    {   'name': 'gyro_bias_z',
                        'type': 'float',
                        'unit': 'rad/s',
                        'description_ja': 'ESKF が推定したジャイロバイアス Z。',
                        'description_en': 'ESKF-estimated gyro bias Z.'},
                    {   'name': 'accel_bias_x',
                        'type': 'float',
                        'unit': 'm/s^2',
                        'description_ja': 'ESKF が推定した加速度バイアス X。',
                        'description_en': 'ESKF-estimated accelerometer bias X.'},
                    {   'name': 'accel_bias_y',
                        'type': 'float',
                        'unit': 'm/s^2',
                        'description_ja': 'ESKF が推定した加速度バイアス Y。',
                        'description_en': 'ESKF-estimated accelerometer bias Y.'},
                    {   'name': 'accel_bias_z',
                        'type': 'float',
                        'unit': 'm/s^2',
                        'description_ja': 'ESKF が推定した加速度バイアス Z。',
                        'description_en': 'ESKF-estimated accelerometer bias Z.'}],
    'posvel': [   {   'name': 'timestamp_us',
                      'type': 'int',
                      'unit': 'us',
                      'description_ja': '機体起動基準のマイクロ秒タイムスタンプ。制御周期が新しい IMU '
                                        '標本を得られなかった周期では、前の IMU 標本と同じ値が連続する '
                                        '（実機で観測済み。行の一意な識別には `seq` を使うこと）。',
                      'description_en': 'Vehicle boot-relative microsecond timestamp. '
                                        "Repeats the previous cycle's value when a "
                                        'control cycle did not receive a new IMU '
                                        'sample (observed on real hardware -- use '
                                        '`seq` to uniquely identify a row).'},
                  {   'name': 'seq',
                      'type': 'int',
                      'unit': 'n/a',
                      'description_ja': '制御周期の通し番号。実機取得では統合パケット 0x50 のヘッダ '
                                        'sequence（16bit、巻き戻りを取得側で展開）× 8 + パケット内 '
                                        'インデックス。SILS では制御周期カウンタ。旧 JSONL からの変換 では、imu '
                                        'ストリームの (timestamp_us, 同一時刻内の出現順) に 対応付けた imu '
                                        '側の行番号を使う。対応が取れない行は空欄。',
                      'description_en': 'Control-cycle sequential number. For a real '
                                        'vehicle capture: the unified packet (0x50) '
                                        'header sequence (16-bit, unwrapped by the '
                                        'capture tool) x 8 + the in-packet sub-index. '
                                        'For SILS: the control-cycle counter. When '
                                        "converted from legacy JSONL: the imu stream's "
                                        'row number, matched by (timestamp_us, '
                                        'occurrence order within that timestamp). '
                                        'Empty when no match is found.'},
                  {   'name': 'pos_x',
                      'type': 'float',
                      'unit': 'm',
                      'description_ja': 'ESKF が推定した位置 X（NED 座標系）。',
                      'description_en': 'ESKF-estimated position X (NED frame).'},
                  {   'name': 'pos_y',
                      'type': 'float',
                      'unit': 'm',
                      'description_ja': 'ESKF が推定した位置 Y（NED 座標系）。',
                      'description_en': 'ESKF-estimated position Y (NED frame).'},
                  {   'name': 'pos_z',
                      'type': 'float',
                      'unit': 'm',
                      'description_ja': 'ESKF が推定した位置 Z（NED 座標系、下向き正）。',
                      'description_en': 'ESKF-estimated position Z (NED frame, '
                                        'positive down).'},
                  {   'name': 'vel_x',
                      'type': 'float',
                      'unit': 'm/s',
                      'description_ja': 'ESKF が推定した速度 X（NED 座標系）。',
                      'description_en': 'ESKF-estimated velocity X (NED frame).'},
                  {   'name': 'vel_y',
                      'type': 'float',
                      'unit': 'm/s',
                      'description_ja': 'ESKF が推定した速度 Y（NED 座標系）。',
                      'description_en': 'ESKF-estimated velocity Y (NED frame).'},
                  {   'name': 'vel_z',
                      'type': 'float',
                      'unit': 'm/s',
                      'description_ja': 'ESKF が推定した速度 Z（NED 座標系、下向き正）。',
                      'description_en': 'ESKF-estimated velocity Z (NED frame, '
                                        'positive down).'}],
    'rate_ref': [   {   'name': 'timestamp_us',
                        'type': 'int',
                        'unit': 'us',
                        'description_ja': '機体起動基準のマイクロ秒タイムスタンプ。ControlTask は IMU '
                                          '標本の時刻をそのまま使うため、制御周期が新しい IMU 標本を '
                                          '得られなかった周期ではこの値が前の周期と同じになる -- しかし rate_ref '
                                          '自体は制御則がその周期に計算した新しい値であり、 timestamp_us '
                                          'が同じでも値は異なり得る（実機で観測済み）。 行の対応付けには '
                                          'timestamp_us ではなく `seq` を使うこと。',
                        'description_en': 'Vehicle boot-relative microsecond '
                                          'timestamp. ControlTask reuses the IMU '
                                          "sample's own timestamp, so this repeats the "
                                          "previous cycle's value when no new IMU "
                                          'sample arrived that cycle -- however '
                                          'rate_ref itself is freshly computed by the '
                                          'control law every cycle, so its value can '
                                          'differ even when timestamp_us is identical '
                                          '(observed on real hardware). Use `seq`, not '
                                          'timestamp_us, to pair rows across streams.'},
                    {   'name': 'seq',
                        'type': 'int',
                        'unit': 'n/a',
                        'description_ja': '制御周期の通し番号。実機取得では統合パケット 0x50 のヘッダ '
                                          'sequence（16bit、巻き戻りを取得側で展開）× 8 + パケット内 '
                                          'インデックス。SILS では制御周期カウンタ。旧 JSONL からの変換 では、imu '
                                          'ストリームの (timestamp_us, 同一時刻内の出現順) に 対応付けた '
                                          'imu 側の行番号を使う。対応が取れない行は空欄。',
                        'description_en': 'Control-cycle sequential number. For a real '
                                          'vehicle capture: the unified packet (0x50) '
                                          'header sequence (16-bit, unwrapped by the '
                                          'capture tool) x 8 + the in-packet '
                                          'sub-index. For SILS: the control-cycle '
                                          'counter. When converted from legacy JSONL: '
                                          "the imu stream's row number, matched by "
                                          '(timestamp_us, occurrence order within that '
                                          'timestamp). Empty when no match is found.'},
                    {   'name': 'rate_ref_roll',
                        'type': 'float',
                        'unit': 'rad/s',
                        'description_ja': '内側ループ（レート制御）のロール角速度目標。',
                        'description_en': 'Inner-loop (rate control) roll angular-rate '
                                          'reference.'},
                    {   'name': 'rate_ref_pitch',
                        'type': 'float',
                        'unit': 'rad/s',
                        'description_ja': '内側ループ（レート制御）のピッチ角速度目標。',
                        'description_en': 'Inner-loop (rate control) pitch '
                                          'angular-rate reference.'},
                    {   'name': 'rate_ref_yaw',
                        'type': 'float',
                        'unit': 'rad/s',
                        'description_ja': '内側ループ（レート制御）のヨー角速度目標。',
                        'description_en': 'Inner-loop (rate control) yaw angular-rate '
                                          'reference.'}],
    'motor': [   {   'name': 'timestamp_us',
                     'type': 'int',
                     'unit': 'us',
                     'description_ja': '機体起動基準のマイクロ秒タイムスタンプ。ControlTask は IMU '
                                       '標本の時刻をそのまま使うため、制御周期が新しい IMU 標本を '
                                       '得られなかった周期ではこの値が前の周期と同じになる -- しかし duty '
                                       '自体はミキサーがその周期に計算した新しい値であり、 timestamp_us '
                                       'が同じでも値は異なり得る（実機で観測済み、 rate_ref と同じ理由）。行の対応付けには '
                                       'timestamp_us ではなく `seq` を使うこと。',
                     'description_en': 'Vehicle boot-relative microsecond timestamp. '
                                       "Repeats the previous cycle's value when no new "
                                       'IMU sample arrived that cycle -- but the duty '
                                       'values themselves are freshly computed by the '
                                       'mixer every cycle, so they can differ even '
                                       'when timestamp_us is identical (observed on '
                                       'real hardware, same reason as rate_ref). Use '
                                       '`seq`, not timestamp_us, to pair rows across '
                                       'streams.'},
                 {   'name': 'seq',
                     'type': 'int',
                     'unit': 'n/a',
                     'description_ja': '制御周期の通し番号。実機取得では統合パケット 0x50 のヘッダ '
                                       'sequence（16bit、巻き戻りを取得側で展開）× 8 + パケット内 '
                                       'インデックス。SILS では制御周期カウンタ。旧 JSONL からの変換 では、imu '
                                       'ストリームの (timestamp_us, 同一時刻内の出現順) に 対応付けた imu '
                                       '側の行番号を使う。対応が取れない行は空欄。',
                     'description_en': 'Control-cycle sequential number. For a real '
                                       'vehicle capture: the unified packet (0x50) '
                                       'header sequence (16-bit, unwrapped by the '
                                       'capture tool) x 8 + the in-packet sub-index. '
                                       'For SILS: the control-cycle counter. When '
                                       "converted from legacy JSONL: the imu stream's "
                                       'row number, matched by (timestamp_us, '
                                       'occurrence order within that timestamp). Empty '
                                       'when no match is found.'},
                 {   'name': 'duty_FR',
                     'type': 'float',
                     'unit': '0..1',
                     'description_ja': '前右モータの実際の duty 比。`sf sysid fit` のプラント入力 '
                                       '（レートループ同定）。',
                     'description_en': 'Actual commanded duty ratio, front-right '
                                       'motor. The real plant input `sf sysid fit` '
                                       'uses for rate-loop identification.'},
                 {   'name': 'duty_RR',
                     'type': 'float',
                     'unit': '0..1',
                     'description_ja': '後右モータの実際の duty 比。',
                     'description_en': 'Actual commanded duty ratio, rear-right '
                                       'motor.'},
                 {   'name': 'duty_RL',
                     'type': 'float',
                     'unit': '0..1',
                     'description_ja': '後左モータの実際の duty 比。',
                     'description_en': 'Actual commanded duty ratio, rear-left motor.'},
                 {   'name': 'duty_FL',
                     'type': 'float',
                     'unit': '0..1',
                     'description_ja': '前左モータの実際の duty 比。',
                     'description_en': 'Actual commanded duty ratio, front-left '
                                       'motor.'}],
    'ctrl_output': [   {   'name': 'timestamp_us',
                           'type': 'int',
                           'unit': 'us',
                           'description_ja': '機体起動基準のマイクロ秒タイムスタンプ。ControlTask は IMU '
                                             '標本の時刻をそのまま使うため、制御周期が新しい IMU 標本を '
                                             '得られなかった周期ではこの値が前の周期と同じになる -- しかし '
                                             '指令推力・トルク自体は制御則がその周期に計算した新しい値であり、 '
                                             'timestamp_us が同じでも値は異なり得る（実機で観測済み、 '
                                             'rate_ref と同じ理由）。行の対応付けには timestamp_us '
                                             'ではなく `seq` を使うこと。',
                           'description_en': 'Vehicle boot-relative microsecond '
                                             "timestamp. Repeats the previous cycle's "
                                             'value when no new IMU sample arrived '
                                             'that cycle -- but the commanded '
                                             'thrust/torque themselves are freshly '
                                             'computed by the control law every cycle, '
                                             'so they can differ even when '
                                             'timestamp_us is identical (observed on '
                                             'real hardware, same reason as rate_ref). '
                                             'Use `seq`, not timestamp_us, to pair '
                                             'rows across streams.'},
                       {   'name': 'seq',
                           'type': 'int',
                           'unit': 'n/a',
                           'description_ja': '制御周期の通し番号。実機取得では統合パケット 0x50 のヘッダ '
                                             'sequence（16bit、巻き戻りを取得側で展開）× 8 + パケット内 '
                                             'インデックス。SILS では制御周期カウンタ。旧 JSONL からの変換 '
                                             'では、imu ストリームの (timestamp_us, 同一時刻内の出現順) '
                                             'に 対応付けた imu 側の行番号を使う。対応が取れない行は空欄。',
                           'description_en': 'Control-cycle sequential number. For a '
                                             'real vehicle capture: the unified packet '
                                             '(0x50) header sequence (16-bit, '
                                             'unwrapped by the capture tool) x 8 + the '
                                             'in-packet sub-index. For SILS: the '
                                             'control-cycle counter. When converted '
                                             "from legacy JSONL: the imu stream's row "
                                             'number, matched by (timestamp_us, '
                                             'occurrence order within that timestamp). '
                                             'Empty when no match is found.'},
                       {   'name': 'thrust',
                           'type': 'float',
                           'unit': 'N',
                           'description_ja': 'ミキサー手前のコントローラ指令推力（合計）。どのミキサーで '
                                             '飛んだかに依存しないプラント入力。',
                           'description_en': 'PRE-MIXER commanded total thrust. A '
                                             'mixer-agnostic plant input (does not '
                                             'depend on which mixer flew).'},
                       {   'name': 'torque_roll',
                           'type': 'float',
                           'unit': 'N*m',
                           'description_ja': 'ミキサー手前のコントローラ指令ロールトルク。',
                           'description_en': 'PRE-MIXER commanded roll body torque.'},
                       {   'name': 'torque_pitch',
                           'type': 'float',
                           'unit': 'N*m',
                           'description_ja': 'ミキサー手前のコントローラ指令ピッチトルク。',
                           'description_en': 'PRE-MIXER commanded pitch body torque.'},
                       {   'name': 'torque_yaw',
                           'type': 'float',
                           'unit': 'N*m',
                           'description_ja': 'ミキサー手前のコントローラ指令ヨートルク。',
                           'description_en': 'PRE-MIXER commanded yaw body torque.'}],
    'flight_phase': [   {   'name': 'timestamp_us',
                            'type': 'int',
                            'unit': 'us',
                            'description_ja': '機体起動基準のマイクロ秒タイムスタンプ。imu.csv と同一パケット由来で、 '
                                              '同じ `seq` の imu.csv 行と同じ値になる（重複し得る。行の識別は '
                                              '`seq`）。',
                            'description_en': 'Vehicle boot-relative microsecond '
                                              'timestamp. Same packet as imu.csv, so '
                                              'equal to the imu.csv row with the same '
                                              '`seq` (may repeat; identify rows by '
                                              '`seq`).'},
                        {   'name': 'seq',
                            'type': 'int',
                            'unit': 'n/a',
                            'description_ja': '制御周期の通し番号。実機取得では統合パケット 0x50 のヘッダ '
                                              'sequence（16bit、巻き戻りを取得側で展開）× 8 + パケット内 '
                                              'インデックス。SILS では制御周期カウンタ。旧 JSONL からの変換 '
                                              'では、imu ストリームの (timestamp_us, 同一時刻内の出現順) '
                                              'に 対応付けた imu 側の行番号を使う。対応が取れない行は空欄。',
                            'description_en': 'Control-cycle sequential number. For a '
                                              'real vehicle capture: the unified '
                                              'packet (0x50) header sequence (16-bit, '
                                              'unwrapped by the capture tool) x 8 + '
                                              'the in-packet sub-index. For SILS: the '
                                              'control-cycle counter. When converted '
                                              "from legacy JSONL: the imu stream's row "
                                              'number, matched by (timestamp_us, '
                                              'occurrence order within that '
                                              'timestamp). Empty when no match is '
                                              'found.'},
                        {   'name': 'flight_state',
                            'type': 'int',
                            'unit': 'enum',
                            'description_ja': '飛行状態（FlightState）を 400Hz で記録。status.csv '
                                              'の同名列は 1Hz なので、状態遷移の時刻はこちらで読むこと。',
                            'description_en': 'Flight state (FlightState) at 400 Hz. '
                                              'status.csv has the same column at only '
                                              '1 Hz -- read state-transition times '
                                              'from this stream.'},
                        {   'name': 'flip_phase',
                            'type': 'int',
                            'unit': 'enum',
                            'description_ja': 'フリップ列生成器のフェーズ。0=Idle（未係合）, 1=Boost, '
                                              '2=Spin, 3=Brake, 4=Recover, 5=Done。',
                            'description_en': 'Flip-sequencer phase. 0=Idle (not '
                                              'engaged), 1=Boost, 2=Spin, 3=Brake, '
                                              '4=Recover, 5=Done.'},
                        {   'name': 'flip_result',
                            'type': 'int',
                            'unit': 'enum',
                            'description_ja': 'フリップの結果（FlipResult）。0=None, 1=Ok, '
                                              '2=AbortedSpinTimeout, '
                                              '3=AbortedGyroLimit, '
                                              '4=AbortedRecoverTimeout。次のフリップが始まる '
                                              'まで直前の結果を保持する（disarm 中は 0）。',
                            'description_en': 'Flip outcome (FlipResult). 0=None, '
                                              '1=Ok, 2=AbortedSpinTimeout, '
                                              '3=AbortedGyroLimit, '
                                              '4=AbortedRecoverTimeout. Holds the last '
                                              'result until the next flip starts (0 '
                                              'while disarmed).'},
                        {   'name': 'flip_phi',
                            'type': 'float',
                            'unit': 'rad',
                            'description_ja': 'フリップ開始からの積算回転角（符号付き ∫ω dt をフリップ方向に正に '
                                              '取ったもの、0 未満はクランプ）。Idle では 0。電文は rad×1000 '
                                              'の int16 （分解能 0.001 rad）。',
                            'description_en': 'Rotation angle accumulated since the '
                                              'flip started (integral of omega dt, '
                                              'positive along the flip direction, '
                                              'clamped at 0). 0 when Idle. Sent as '
                                              'int16 rad x 1000 (0.001 rad '
                                              'resolution).'}],
    'flight_flags': [   {   'name': 'timestamp_us',
                            'type': 'int',
                            'unit': 'us',
                            'description_ja': '機体起動基準のマイクロ秒タイムスタンプ（統合パケット最終サンプルの IMU '
                                              '時刻）。',
                            'description_en': 'Vehicle boot-relative microsecond '
                                              'timestamp (IMU time of the unified '
                                              "packet's last sample)."},
                        {   'name': 'pilot_arm',
                            'type': 'int',
                            'unit': '0/1',
                            'description_ja': '送信機の ARM スイッチ（制御フラグ bit0）。',
                            'description_en': 'Transmitter ARM switch (control flags '
                                              'bit0).'},
                        {   'name': 'pilot_flip',
                            'type': 'int',
                            'unit': '0/1',
                            'description_ja': '送信機の FLIP ボタン（制御フラグ bit1）。',
                            'description_en': 'Transmitter FLIP button (control flags '
                                              'bit1).'},
                        {   'name': 'flip_ready',
                            'type': 'int',
                            'unit': '0/1',
                            'description_ja': '制御器のフリップ実行条件 C2-C8 '
                                              'が成立（ControllerStatus.flip_ready）。 '
                                              '制御器が最後に発行した値で、disarm '
                                              '中は更新されない（flight_phase の flight_state '
                                              'と合わせて読む）。',
                            'description_en': 'Controller flip execution conditions '
                                              'C2-C8 hold '
                                              '(ControllerStatus.flip_ready). The last '
                                              'value the controller published; not '
                                              'updated while disarmed (read together '
                                              'with flight_phase.flight_state).'},
                        {   'name': 'flip_block_reason',
                            'type': 'int',
                            'unit': 'enum',
                            'description_ja': 'フリップ不成立理由（FlipBlockReason）。0=None, '
                                              '1=NotFlying, 2=TooLow, 3=NotSteady, '
                                              '4=BatteryLow, 5=EstimatorUnhealthy, '
                                              '6=Cooldown, 7=Busy, 8=SourceConflict, '
                                              '9=Disabled（flip.enable=0）。flip_ready=0 '
                                              'のときのみ意味を持つ。',
                            'description_en': 'Why a flip is blocked '
                                              '(FlipBlockReason). 0=None, 1=NotFlying, '
                                              '2=TooLow, 3=NotSteady, 4=BatteryLow, '
                                              '5=EstimatorUnhealthy, 6=Cooldown, '
                                              '7=Busy, 8=SourceConflict, 9=Disabled '
                                              '(flip.enable=0). Meaningful only when '
                                              'flip_ready=0.'},
                        {   'name': 'arm_block',
                            'type': 'int',
                            'unit': 'enum',
                            'description_ja': 'ARM '
                                              '前判定の阻害理由（ArmBlock、SystemMode.arm_block）。0=None（判定を通る）, '
                                              '1=Pairing, 2=Battery, 3=Calibrating, '
                                              '4=BenchRelevel, 5=TiltPending, '
                                              '6=TiltMismatch, 7=TofSilent（下向き ToF '
                                              'の出力停止のエピソード中: 新サンプルが来ないか、推定器がまだ ToF '
                                              'を取り込み直していない。ACRO を含む全モードで ARM を拒否）。',
                            'description_en': 'Pre-arm gate block reason (ArmBlock, '
                                              'SystemMode.arm_block). 0=None (gates '
                                              'pass), 1=Pairing, 2=Battery, '
                                              '3=Calibrating, 4=BenchRelevel, '
                                              '5=TiltPending, 6=TiltMismatch, '
                                              '7=TofSilent (a downward-ToF silence '
                                              'episode: no new samples, or the '
                                              'estimator has not re-acquired the ToF '
                                              'yet; ARM is refused in every mode, ACRO '
                                              'included).'},
                        {   'name': 'attitude_mismatch',
                            'type': 'int',
                            'unit': '0/1',
                            'description_ja': '地上で推定姿勢が重力方向と不一致（SystemStatus.attitude_mismatch）。',
                            'description_en': 'On the ground the estimated attitude '
                                              'disagrees with gravity '
                                              '(SystemStatus.attitude_mismatch).'},
                        {   'name': 'attitude_verified',
                            'type': 'int',
                            'unit': '0/1',
                            'description_ja': '地上で姿勢チェックが判定済みかつ一致（SystemStatus.attitude_verified）。ARM '
                                              'に必須。',
                            'description_en': 'On the ground the attitude check has '
                                              'judged and agrees '
                                              '(SystemStatus.attitude_verified). '
                                              'Required for ARM.'}],
    'tof_silence': [   {   'name': 'timestamp_us',
                           'type': 'int',
                           'unit': 'us',
                           'description_ja': '機体起動基準のマイクロ秒タイムスタンプ（統合パケット最終サンプルの IMU '
                                             '時刻）。',
                           'description_en': 'Vehicle boot-relative microsecond '
                                             'timestamp (IMU time of the unified '
                                             "packet's last sample)."},
                       {   'name': 'vertical_velocity_up',
                           'type': 'float',
                           'unit': 'm/s',
                           'description_ja': '加速度計の積分に基づく鉛直速度の推定（上が正。ControllerStatus.vertical_velocity_up）。ToF '
                                             'なし降下の速度ループが使う値で、ESKF '
                                             'の速度ではない。制御器が最後に発行した値で、disarm '
                                             '中は更新されない（flight_phase の flight_state '
                                             'と合わせて読む）。',
                           'description_en': 'Accelerometer-integral vertical velocity '
                                             'estimate, up positive '
                                             '(ControllerStatus.vertical_velocity_up). '
                                             'The value the velocity loop of the '
                                             'descent without a ToF uses, not the ESKF '
                                             'velocity. The last value the controller '
                                             'published; not updated while disarmed '
                                             '(read together with '
                                             'flight_phase.flight_state).'},
                       {   'name': 'vertical_rise_m',
                           'type': 'float',
                           'unit': 'm',
                           'description_ja': '機体が地上で最後に静止してからの上昇量の推定（ControllerStatus.vertical_rise_m。静止中は '
                                             '0）。加速度の積分なのでオフセット誤差で時間とともにずれる。制御器が最後に発行した値で、disarm '
                                             '中は更新されない。',
                           'description_en': 'Estimated rise since the craft last '
                                             'rested on the ground '
                                             '(ControllerStatus.vertical_rise_m; 0 at '
                                             'rest). An accelerometer integral, so an '
                                             'offset error makes it drift with time. '
                                             'The last value the controller published; '
                                             'not updated while disarmed.'},
                       {   'name': 'descent_thrust_ratio',
                           'type': 'float',
                           'unit': '-',
                           'description_ja': 'ToF なし降下の指令推力 ÷ '
                                             '支持推力（ControllerStatus.blind_thrust_ratio）。0 '
                                             'は ToF なし降下をしていない。上限は '
                                             '0.95（機体を支える推力より小さく、上昇できない）。',
                           'description_en': 'Commanded thrust / support thrust of the '
                                             'descent without a ToF '
                                             '(ControllerStatus.blind_thrust_ratio). 0 '
                                             '= no such descent. The ceiling is 0.95 '
                                             '(below the thrust that holds the craft, '
                                             'so it cannot climb).'},
                       {   'name': 'tof_silent',
                           'type': 'int',
                           'unit': '0/1',
                           'description_ja': '下向き ToF '
                                             'の出力停止のエピソード中（FailsafeStatus.tof_silent）。新サンプルが '
                                             '0.3 s 来ない、飛行中に無効サンプルだけが続く、または推定器がまだ ToF '
                                             'を取り込み直していない間 1。',
                           'description_en': 'A downward-ToF silence episode is in '
                                             'progress (FailsafeStatus.tof_silent): no '
                                             'new sample for 0.3 s, only invalid '
                                             'samples while flying, or the estimator '
                                             'has not re-acquired the ToF yet.'},
                       {   'name': 'tof_reason',
                           'type': 'int',
                           'unit': 'enum',
                           'description_ja': '出力停止の理由（ToFSilenceReason、FailsafeStatus.tof_reason）。0=None, '
                                             '1=NoSample（新サンプルが来ない）, '
                                             '2=InvalidStuck（飛行中に無効サンプルだけ）, '
                                             '3=Reacquiring（サンプルは戻ったが推定器が取り込み直していない）, '
                                             '4=StatusStale（failsafe_status '
                                             '自体が更新されない。読む側が付ける）。tof_silent=0 のときは 0。',
                           'description_en': 'Why the ToF is silent (ToFSilenceReason, '
                                             'FailsafeStatus.tof_reason). 0=None, '
                                             '1=NoSample, 2=InvalidStuck (only invalid '
                                             'samples while flying), 3=Reacquiring '
                                             '(samples are back, the estimator has not '
                                             're-acquired the ToF), 4=StatusStale '
                                             '(failsafe_status itself is not '
                                             'refreshed; set by the reader). 0 while '
                                             'tof_silent=0.'},
                       {   'name': 'tof_altitude_reliable',
                           'type': 'int',
                           'unit': '0/1',
                           'description_ja': 'ToF '
                                             'の高度を信用できる（ToFHealth.altitude_reliable）: '
                                             '推定器が小さなイノベーションでサンプルを連続して採用し、ToF '
                                             'が一定時間生存している。',
                           'description_en': 'The ToF altitude can be trusted '
                                             '(ToFHealth.altitude_reliable): the '
                                             'estimator adopted samples in a row with '
                                             'a small innovation and the ToF has been '
                                             'alive for a set time.'},
                       {   'name': 'tof_invalid_stuck',
                           'type': 'int',
                           'unit': '0/1',
                           'description_ja': '飛行中に無効サンプルだけが続いている（ToFHealth.invalid_stuck）。地上の無効は正常なので '
                                             '0。',
                           'description_en': 'Flying, and only invalid samples for a '
                                             'set time (ToFHealth.invalid_stuck). 0 on '
                                             'the ground, where invalid is normal.'},
                       {   'name': 'tof_status_stale',
                           'type': 'int',
                           'unit': '0/1',
                           'description_ja': 'failsafe_status 自体が更新されていない（表示用の判定。1 '
                                             'のとき読む側は ToF を出力停止と扱う）。',
                           'description_en': 'failsafe_status itself is no longer '
                                             'refreshed (a display test; a reader '
                                             'treats the ToF as silent while it is '
                                             '1).'},
                       {   'name': 'mode_block',
                           'type': 'int',
                           'unit': 'enum',
                           'description_ja': '直近のフライトモード変更要求が拒否された理由（ModeBlock、SystemMode.mode_block）。0=None（拒否中の要求なし）, '
                                             '1=TofSilent（地上で ALT_HOLD/POS_HOLD '
                                             'を拒否。要求は持続し、エピソードが終わると自動で適用される）, '
                                             '2=TofSwitchConsumed（飛行中のエピソードで '
                                             'ALT_HOLD/POS_HOLD '
                                             'を拒否。スイッチのエッジは消費され、パイロットが入れ直す必要がある）。',
                           'description_en': 'Why the latest flight-mode change '
                                             'request was refused (ModeBlock, '
                                             'SystemMode.mode_block). 0=None (no '
                                             'refused request pending), 1=TofSilent '
                                             '(ALT_HOLD/POS_HOLD refused on the '
                                             'ground; the request persists and applies '
                                             'by itself when the episode ends), '
                                             '2=TofSwitchConsumed (refused in flight '
                                             'during an episode; the switch edge is '
                                             'consumed and the pilot must flip the '
                                             'switch again).'}],
    'pilot': [   {   'name': 'timestamp_us',
                     'type': 'int',
                     'unit': 'us',
                     'description_ja': '機体起動基準のマイクロ秒タイムスタンプ。',
                     'description_en': 'Vehicle boot-relative microsecond timestamp.'},
                 {   'name': 'throttle',
                     'type': 'float',
                     'unit': '0..1',
                     'description_ja': '操縦スティックのスロットル入力。',
                     'description_en': 'Pilot stick throttle input.'},
                 {   'name': 'roll',
                     'type': 'float',
                     'unit': '-1..1',
                     'description_ja': '操縦スティックのロール入力。',
                     'description_en': 'Pilot stick roll input.'},
                 {   'name': 'pitch',
                     'type': 'float',
                     'unit': '-1..1',
                     'description_ja': '操縦スティックのピッチ入力。',
                     'description_en': 'Pilot stick pitch input.'},
                 {   'name': 'yaw',
                     'type': 'float',
                     'unit': '-1..1',
                     'description_ja': '操縦スティックのヨー入力。',
                     'description_en': 'Pilot stick yaw input.'}],
    'ctrl_ref': [   {   'name': 'timestamp_us',
                        'type': 'int',
                        'unit': 'us',
                        'description_ja': '機体起動基準のマイクロ秒タイムスタンプ。',
                        'description_en': 'Vehicle boot-relative microsecond '
                                          'timestamp.'},
                    {   'name': 'flight_mode',
                        'type': 'int',
                        'unit': 'enum',
                        'description_ja': '飛行モード。0=ACRO, 1=STABILIZE, 2=ALT_HOLD, '
                                          '3=POS_HOLD。',
                        'description_en': 'Flight mode. 0=ACRO, 1=STABILIZE, '
                                          '2=ALT_HOLD, 3=POS_HOLD.'},
                    {   'name': 'angle_ref_roll',
                        'type': 'float',
                        'unit': 'rad',
                        'description_ja': '外側ループ（姿勢制御）のロール角目標。',
                        'description_en': 'Outer-loop (attitude control) roll angle '
                                          'reference.'},
                    {   'name': 'angle_ref_pitch',
                        'type': 'float',
                        'unit': 'rad',
                        'description_ja': '外側ループ（姿勢制御）のピッチ角目標。',
                        'description_en': 'Outer-loop (attitude control) pitch angle '
                                          'reference.'},
                    {   'name': 'total_thrust',
                        'type': 'float',
                        'unit': 'N',
                        'description_ja': 'コントローラが計算した合計推力指令（50Hz）。',
                        'description_en': 'Controller-computed total thrust command '
                                          '(50 Hz).'},
                    {   'name': 'duty_FR',
                        'type': 'float',
                        'unit': '0..1',
                        'description_ja': '前右モータの duty 比（50Hz、CtrlRef パケット由来）。400Hz の '
                                          '実測値は motor.csv を使うこと。',
                        'description_en': 'Front-right motor duty ratio (50 Hz, from '
                                          'the CtrlRef packet). Prefer motor.csv for '
                                          'the 400 Hz measured value.'},
                    {   'name': 'duty_RR',
                        'type': 'float',
                        'unit': '0..1',
                        'description_ja': '後右モータの duty 比（50Hz、CtrlRef パケット由来）。',
                        'description_en': 'Rear-right motor duty ratio (50 Hz, from '
                                          'the CtrlRef packet).'},
                    {   'name': 'duty_RL',
                        'type': 'float',
                        'unit': '0..1',
                        'description_ja': '後左モータの duty 比（50Hz、CtrlRef パケット由来）。',
                        'description_en': 'Rear-left motor duty ratio (50 Hz, from the '
                                          'CtrlRef packet).'},
                    {   'name': 'duty_FL',
                        'type': 'float',
                        'unit': '0..1',
                        'description_ja': '前左モータの duty 比（50Hz、CtrlRef パケット由来）。',
                        'description_en': 'Front-left motor duty ratio (50 Hz, from '
                                          'the CtrlRef packet).'},
                    {   'name': 'alt_setpoint',
                        'type': 'float',
                        'unit': 'm',
                        'description_ja': '高度保持の目標高度（ALT_HOLD/POS_HOLD）。',
                        'description_en': 'Altitude-hold target altitude '
                                          '(ALT_HOLD/POS_HOLD).'},
                    {   'name': 'alt_vel_target',
                        'type': 'float',
                        'unit': 'm/s',
                        'description_ja': '高度制御の目標上昇率。',
                        'description_en': 'Altitude-loop target climb rate.'},
                    {   'name': 'climb_rate_cmd',
                        'type': 'float',
                        'unit': 'm/s',
                        'description_ja': '操縦入力から生成した上昇率指令。',
                        'description_en': 'Climb-rate command derived from pilot '
                                          'input.'},
                    {   'name': 'pos_setpoint_x',
                        'type': 'float',
                        'unit': 'm',
                        'description_ja': '水平位置保持の目標位置 X（POS_HOLD、NED 座標系）。',
                        'description_en': 'Position-hold target X (POS_HOLD, NED '
                                          'frame).'},
                    {   'name': 'pos_setpoint_y',
                        'type': 'float',
                        'unit': 'm',
                        'description_ja': '水平位置保持の目標位置 Y（POS_HOLD、NED 座標系）。',
                        'description_en': 'Position-hold target Y (POS_HOLD, NED '
                                          'frame).'},
                    {   'name': 'thrust_excitation_state',
                        'type': 'int',
                        'unit': 'bitfield',
                        'description_ja': '推力励振の状態。下位 3 ビット（値 & 7）が状態（0 なし・1 待機・2 '
                                          '立ち上げ・3 実行・4 立ち下げ）、ビット 3〜4 （値 >> 3）が波形（1 '
                                          '多重正弦波・2 階段）。励振が動いていない間と、旧ファームと DISARM 中は '
                                          '0。励振の信号そのものは記録せず、 '
                                          '`protocol/spec/thrust_excitation.yaml` の表から '
                                          'PC が再生成する（実行の始まりは `ctrl_output` '
                                          'の推力の応答に合わせる）。',
                        'description_en': 'State of the thrust excitation. The low 3 '
                                          'bits (value & 7) are the state (0 none, 1 '
                                          'standby, 2 ramp-up, 3 running, 4 ramp-down) '
                                          'and bits 3 to 4 (value >> 3) the waveform '
                                          '(1 multisine, 2 steps). 0 while no '
                                          'excitation runs, on older firmware and '
                                          'while disarmed. The signal itself is not '
                                          'logged: the PC regenerates it from the '
                                          'table of '
                                          '`protocol/spec/thrust_excitation.yaml` (the '
                                          'start of a run is aligned with the response '
                                          'of the `ctrl_output` thrust).'},
                    {   'name': 'thrust_excitation_amplitude',
                        'type': 'int',
                        'unit': '1/1000 of the hover thrust',
                        'description_ja': '受理した推力励振の振幅（ホバー推力の千分率。10 % なら '
                                          '100）。励振が動いていない間は 0。',
                        'description_en': 'Amplitude of the accepted thrust excitation '
                                          'in 1/1000 of the hover thrust (100 for 10 '
                                          '%). 0 while no excitation runs.'}],
    'baro': [   {   'name': 'timestamp_us',
                    'type': 'int',
                    'unit': 'us',
                    'description_ja': '機体起動基準のマイクロ秒タイムスタンプ。',
                    'description_en': 'Vehicle boot-relative microsecond timestamp.'},
                {   'name': 'altitude',
                    'type': 'float',
                    'unit': 'm',
                    'description_ja': 'BMP280 の絶対の気圧高度 44330·(1 − '
                                      '(p/101325)^0.1903)（起動時気圧に対する相対値ではない）。天候と場所で変わる '
                                      '（実機ログで −50 m、−14 m、+80 m、+780 m を観測）。センサの変換は約 '
                                      '13 Hz で本ストリームは 50 Hz のため、同じ値が 3〜4 '
                                      '回繰り返す（新しい変換は気圧の変化で見分ける）。床からの高さは baro_height '
                                      'ストリームを使う。',
                    'description_en': 'ABSOLUTE pressure altitude of the BMP280, '
                                      '44330·(1 − (p/101325)^0.1903) (not relative to '
                                      'the power-on pressure). It depends on weather '
                                      'and place (real logs read −50 m, −14 m, +80 m, '
                                      '+780 m). The sensor converts at about 13 Hz '
                                      'while this stream is 50 Hz, so each value '
                                      'repeats 3-4 times (a new conversion is '
                                      'recognised by a change of pressure). For the '
                                      'height above the floor use the baro_height '
                                      'stream.'},
                {   'name': 'pressure',
                    'type': 'float',
                    'unit': 'Pa',
                    'description_ja': '気圧。本書の SI 規約どおり Pa で統一する。電文上は hPa で '
                                      '送られる（data_stream_wire.hpp の WireBaro 構造体コメント '
                                      '「電文上は hPa、ファーム内部は Pa」参照）ため、変換時に ×100 して記録する。',
                    'description_en': "Pressure, unified to Pa per this document's SI "
                                      'convention. The wire sends hPa (see the '
                                      'WireBaro struct comment in '
                                      'data_stream_wire.hpp: "hPa on the wire, Pa '
                                      'inside the firmware"), so the conversion '
                                      'multiplies by 100 before recording.'}],
    'baro_height': [   {   'name': 'timestamp_us',
                           'type': 'int',
                           'unit': 'us',
                           'description_ja': '機体起動基準のマイクロ秒タイムスタンプ（気圧計サンプルの時刻）。',
                           'description_en': 'Vehicle boot-relative microsecond '
                                             'timestamp (time of the barometer '
                                             'sample).'},
                       {   'name': 'height',
                           'type': 'float',
                           'unit': 'm',
                           'description_ja': '床からの気圧高度（オフセット補正済み）。valid=1 のときだけ有効。',
                           'description_en': 'Barometric height above the floor, '
                                             'offset-corrected; valid only when '
                                             '`valid`=1.'},
                       {   'name': 'offset',
                           'type': 'float',
                           'unit': 'm',
                           'description_ja': 'ToF から学習したオフセット（プロペラの吹き下ろしとドリフトの分）。',
                           'description_en': 'Offset learned from the ToF (the '
                                             'propeller-wash term and the drift).'},
                       {   'name': 'valid',
                           'type': 'int',
                           'unit': '0/1',
                           'description_ja': '床のゼロを持つか、オフセットを学習済みで、height が有効。',
                           'description_en': 'A floor zero is held or an offset is '
                                             'learned, so `height` is valid.'},
                       {   'name': 'learned',
                           'type': 'int',
                           'unit': '0/1',
                           'description_ja': '最後の ARM 以降にオフセットを学習した。',
                           'description_en': 'The offset was learned since the last '
                                             'ARM.'},
                       {   'name': 'offset_age',
                           'type': 'float',
                           'unit': 's',
                           'description_ja': 'オフセットを最後に学習してからの経過時間（電文は 0.1 s 単位。−1 '
                                             'は未学習）。',
                           'description_en': 'Time since the offset was last learned '
                                             '(0.1 s units on the wire; -1 = never '
                                             'learned).'}],
    'tof_sample': [   {   'name': 'timestamp_us',
                          'type': 'int',
                          'unit': 'us',
                          'description_ja': '機体起動基準のマイクロ秒タイムスタンプ（読み出しと後処理が終わった時刻。tof_bottom '
                                            'と同じ刻印）。',
                          'description_en': 'Vehicle boot-relative microsecond '
                                            'timestamp (the time read and '
                                            'post-processing finished; the same stamp '
                                            'as tof_bottom).'},
                      {   'name': 'ready_us',
                          'type': 'int',
                          'unit': 'us',
                          'description_ja': '「データ準備完了」を確かめた時刻（= timestamp_us − '
                                            'processing_us。機体起動基準）。',
                          'description_en': "Time the firmware confirmed 'data ready' "
                                            '(= timestamp_us - processing_us; vehicle '
                                            'boot-relative).'},
                      {   'name': 'processing_us',
                          'type': 'int',
                          'unit': 'us',
                          'description_ja': '準備完了の確認から読み出し・後処理の完了までの時間。65535 us で飽和。',
                          'description_en': "Time from 'data ready' confirmed to read "
                                            'and post-processing done. Saturates at '
                                            '65535 us.'},
                      {   'name': 'stream_count',
                          'type': 'int',
                          'unit': 'count',
                          'description_ja': 'センサの測距の通し番号（ドライバの StreamCount の下位 8 '
                                            'ビット。256 '
                                            'で一周）。連続しない行は取りこぼし、同じ値の繰り返しは同じフレームの再読み出し。',
                          'description_en': 'Sensor frame counter (low 8 bits of the '
                                            "driver's StreamCount; wraps at 256). A "
                                            'jump means missed frames, a repeat means '
                                            'the same frame read again.'},
                      {   'name': 'edge_wait_us',
                          'type': 'int',
                          'unit': 'us',
                          'description_ja': '最後の GPIO1 '
                                            'の立ち下がり（センサの「測距の完了」）から「データ準備完了」を確かめるまでの時間（= '
                                            'ready_us − 完了の時刻）。 65535 は「不明または 65535 us '
                                            '以上」で、前の標本から立ち下がりが 1 回も無かったとき（SILS では常に）も '
                                            '65535。 集計では 65535 の行を除く。完了の時刻 = ready_us '
                                            '− edge_wait_us。',
                          'description_en': 'Time from the last GPIO1 falling edge '
                                            '(the sensor\'s "measurement done") to the '
                                            'moment the firmware confirmed "data '
                                            'ready" (= ready_us - completion time). '
                                            '65535 means "unknown or 65535 us or '
                                            'more", and is also written when no edge '
                                            'came since the previous sample (always, '
                                            'in the SILS). Statistics skip the 65535 '
                                            'rows. Completion time = ready_us - '
                                            'edge_wait_us.'},
                      {   'name': 'irq_count',
                          'type': 'int',
                          'unit': 'count',
                          'description_ja': '前の標本からの GPIO1 の立ち下がりの数（63 で飽和）。正常は 1。0 '
                                            'は立ち下がりを受けていない（割り込みが無効・取りこぼし・SILS）、2 '
                                            '以上は雑音または取りこぼした標本。',
                          'description_en': 'GPIO1 falling edges since the previous '
                                            'sample (saturating at 63). Normal is 1. 0 '
                                            '= no edge received (interrupt off, '
                                            'missed, SILS); 2 or more = noise or a '
                                            'sample that was missed.'},
                      {   'name': 'woke_by_irq',
                          'type': 'int',
                          'unit': 'bool',
                          'description_ja': '1 = この標本の読みを割り込みの起床が始めた（命令 `tof wait irq` '
                                            'の読み方）。0 = 33 ms '
                                            'ごとの確認（既定の読み方、または割り込みが来ずに時間切れの後の読み）。',
                          'description_en': '1 = the interrupt wake-up started the '
                                            'read of this sample (the read method of '
                                            '`tof wait irq`). 0 = the 33 ms check (the '
                                            'default method, or the read after a '
                                            'time-out without an edge).'},
                      {   'name': 'range_status',
                          'type': 'int',
                          'unit': 'enum',
                          'description_ja': '選んだ対象の VL53LX range status（0 = 有効、254 = '
                                            '全対象が無効、255 = 対象なし）。tof_bottom.status '
                                            'と同じ値。',
                          'description_en': 'VL53LX range status of the selected '
                                            'target (0 = valid, 254 = every target '
                                            'invalid, 255 = no target). Same as '
                                            'tof_bottom.status.'},
                      {   'name': 'signal_rate',
                          'type': 'float',
                          'unit': 'Mcps',
                          'description_ja': '反射信号レート（メガカウント毎秒）。電文は 1/256 Mcps 刻みの '
                                            'uint16（約 0.004 Mcps の分解能）。',
                          'description_en': 'Return signal rate in megacounts per '
                                            'second. On the wire a uint16 in 1/256 '
                                            'Mcps steps (about 0.004 Mcps '
                                            'resolution).'},
                      {   'name': 'ambient_rate',
                          'type': 'float',
                          'unit': 'Mcps',
                          'description_ja': '環境光レート（メガカウント毎秒）。電文は 1/256 Mcps 刻みの '
                                            'uint16。',
                          'description_en': 'Ambient light rate in megacounts per '
                                            'second. On the wire a uint16 in 1/256 '
                                            'Mcps steps.'},
                      {   'name': 'prev_clear_us',
                          'type': 'int',
                          'unit': 'us',
                          'description_ja': '「前の」標本の後に行った、クリアと次の測距の開始（ClearInterruptAndStartMeasurement）にかかった時間（前の標本の '
                                            'timestamp_us '
                                            'からクリアの完了まで）。発行より後でないと分からないので、次の標本の行に載る。65535 '
                                            'で飽和。最初の標本は 0。 前の行の timestamp_us '
                                            'に足すと、クリアの完了の時刻になる。',
                          'description_en': 'Time the clear and restart '
                                            '(ClearInterruptAndStartMeasurement) took '
                                            'after the PREVIOUS sample (from the '
                                            "previous sample's timestamp_us to the end "
                                            'of the clear). Known only after '
                                            'publishing, so it rides on the next '
                                            "sample's row. Saturates at 65535. 0 for "
                                            'the first sample. Added to the previous '
                                            "row's timestamp_us it gives the time the "
                                            'clear finished.'}],
    'tof_bottom': [   {   'name': 'timestamp_us',
                          'type': 'int',
                          'unit': 'us',
                          'description_ja': '機体起動基準のマイクロ秒タイムスタンプ。',
                          'description_en': 'Vehicle boot-relative microsecond '
                                            'timestamp.'},
                      {   'name': 'distance',
                          'type': 'float',
                          'unit': 'm',
                          'description_ja': '下向き ToF センサが測定した距離。',
                          'description_en': 'Distance measured by the downward-facing '
                                            'ToF sensor.'},
                      {   'name': 'status',
                          'type': 'int',
                          'unit': 'enum',
                          'description_ja': 'センサ状態。0 = 有効値。',
                          'description_en': 'Sensor status. 0 = valid reading.'}],
    'tof_front': [   {   'name': 'timestamp_us',
                         'type': 'int',
                         'unit': 'us',
                         'description_ja': '機体起動基準のマイクロ秒タイムスタンプ。',
                         'description_en': 'Vehicle boot-relative microsecond '
                                           'timestamp.'},
                     {   'name': 'distance',
                         'type': 'float',
                         'unit': 'm',
                         'description_ja': '前向き ToF センサが測定した距離。',
                         'description_en': 'Distance measured by the forward-facing '
                                           'ToF sensor.'},
                     {   'name': 'status',
                         'type': 'int',
                         'unit': 'enum',
                         'description_ja': 'センサ状態。0 = 有効値。',
                         'description_en': 'Sensor status. 0 = valid reading.'}],
    'flow': [   {   'name': 'timestamp_us',
                    'type': 'int',
                    'unit': 'us',
                    'description_ja': '機体起動基準のマイクロ秒タイムスタンプ。',
                    'description_en': 'Vehicle boot-relative microsecond timestamp.'},
                {   'name': 'dx',
                    'type': 'int',
                    'unit': 'counts',
                    'description_ja': 'オプティカルフローの X 方向積算カウント。',
                    'description_en': 'Optical flow accumulated count, X axis.'},
                {   'name': 'dy',
                    'type': 'int',
                    'unit': 'counts',
                    'description_ja': 'オプティカルフローの Y 方向積算カウント。',
                    'description_en': 'Optical flow accumulated count, Y axis.'},
                {   'name': 'quality',
                    'type': 'int',
                    'unit': '0..255',
                    'description_ja': 'フローセンサの信頼度指標。',
                    'description_en': 'Flow sensor quality/confidence metric.'}],
    'mag': [   {   'name': 'timestamp_us',
                   'type': 'int',
                   'unit': 'us',
                   'description_ja': '機体起動基準のマイクロ秒タイムスタンプ。',
                   'description_en': 'Vehicle boot-relative microsecond timestamp.'},
               {   'name': 'x',
                   'type': 'float',
                   'unit': 'uT',
                   'description_ja': '地磁気 X（機体座標系）。',
                   'description_en': 'Magnetic field X (body frame).'},
               {   'name': 'y',
                   'type': 'float',
                   'unit': 'uT',
                   'description_ja': '地磁気 Y（機体座標系）。',
                   'description_en': 'Magnetic field Y (body frame).'},
               {   'name': 'z',
                   'type': 'float',
                   'unit': 'uT',
                   'description_ja': '地磁気 Z（機体座標系）。',
                   'description_en': 'Magnetic field Z (body frame).'}],
    'status': [   {   'name': 'timestamp_us',
                      'type': 'int',
                      'unit': 'us',
                      'description_ja': '機体起動基準のマイクロ秒タイムスタンプ。Status パケットは uptime_ms '
                                        'しか持たないため timestamp_us = uptime_ms * 1000。',
                      'description_en': 'Vehicle boot-relative microsecond timestamp. '
                                        'The Status packet only carries uptime_ms, so '
                                        'timestamp_us = uptime_ms * 1000.'},
                  {   'name': 'uptime_ms',
                      'type': 'int',
                      'unit': 'ms',
                      'description_ja': '起動からの経過時間。',
                      'description_en': 'Elapsed time since boot.'},
                  {   'name': 'voltage',
                      'type': 'float',
                      'unit': 'V',
                      'description_ja': 'バッテリ電圧。',
                      'description_en': 'Battery voltage.'},
                  {   'name': 'current_ma',
                      'type': 'float',
                      'unit': 'mA',
                      'description_ja': 'バッテリ電流。StatusPacket v3 (57B) 以降のみ送信。旧ファーム '
                                        '（v1/v2）を読んだ場合はこの列が空欄になる。2026-10-30 の修正 '
                                        '（シャント抵抗値 0.1 Ω → 0.01 Ω）より前のファームで記録した '
                                        'ログの値は、真の電池電流の 1/10 である。',
                      'description_en': 'Battery current. Sent only by StatusPacket v3 '
                                        '(57B) and later; empty when the source '
                                        'firmware only sent v1/v2. Logs recorded by '
                                        'firmware before the 2026-10-30 fix (shunt '
                                        'resistor 0.1 ohm -> 0.01 ohm) contain 1/10 of '
                                        'the true battery current.'},
                  {   'name': 'flight_state',
                      'type': 'int',
                      'unit': 'enum',
                      'description_ja': '飛行状態（FlightState、起動シーケンス〜飛行〜着陸）。',
                      'description_en': 'Flight state (FlightState enum: boot '
                                        'sequence, flight, landing, ...).'},
                  {   'name': 'sensor_health',
                      'type': 'int',
                      'unit': 'bitmask',
                      'description_ja': 'センサ健全性（鮮度OK）のビットマスク。bit0 = IMU, bit1 = 地磁気, '
                                        'bit2 = 気圧, bit3 = 下向き ToF, bit4 = オプティカルフロー, '
                                        'bit5 = 電源モニタ, bit6 = 前方 ToF（任意センサ。非搭載・未検出なら常に '
                                        '0。旧ログには bit6 がなく 0 と読める）。',
                      'description_en': 'Sensor health (fresh-data) bitmask. bit0 = '
                                        'IMU, bit1 = magnetometer, bit2 = barometer, '
                                        'bit3 = bottom ToF, bit4 = optical flow, bit5 '
                                        '= power monitor, bit6 = front ToF (optional; '
                                        'always 0 when absent or not detected; older '
                                        'logs have no bit6 and read as 0).'},
                  {   'name': 'eskf_status',
                      'type': 'int',
                      'unit': 'bitmask',
                      'description_ja': 'ESKF 状態のビットマスク。bit0 = 推定器初期化済み。',
                      'description_en': 'ESKF status bitmask. bit0 = estimator '
                                        'initialized.'},
                  {   'name': 'reset_reason',
                      'type': 'int',
                      'unit': 'enum',
                      'description_ja': '起動時リセット理由（esp_reset_reason()）。1=POWERON, '
                                        '3=SW, 4=PANIC, 5=INT_WDT, 6=TASK_WDT, '
                                        '9=BROWNOUT 等。',
                      'description_en': 'Boot-time reset reason from '
                                        'esp_reset_reason(). E.g. 1=POWERON, 3=SW, '
                                        '4=PANIC, 5=INT_WDT, 6=TASK_WDT, 9=BROWNOUT.'},
                  {   'name': 'pid_roll_kp',
                      'type': 'float',
                      'unit': 'unitless (gain)',
                      'description_ja': 'ロールレート PID の比例ゲイン（時刻付きで記録することで飛行中の '
                                        '自動チューニングによる変更を追える）。',
                      'description_en': 'Roll-rate PID proportional gain (timestamped '
                                        'so an in-flight autotune/gain change over the '
                                        'flight can be traced).'},
                  {   'name': 'pid_roll_ti',
                      'type': 'float',
                      'unit': 's',
                      'description_ja': 'ロールレート PID の積分時間。',
                      'description_en': 'Roll-rate PID integral time.'},
                  {   'name': 'pid_roll_td',
                      'type': 'float',
                      'unit': 's',
                      'description_ja': 'ロールレート PID の微分時間。',
                      'description_en': 'Roll-rate PID derivative time.'},
                  {   'name': 'pid_pitch_kp',
                      'type': 'float',
                      'unit': 'unitless (gain)',
                      'description_ja': 'ピッチレート PID の比例ゲイン。',
                      'description_en': 'Pitch-rate PID proportional gain.'},
                  {   'name': 'pid_pitch_ti',
                      'type': 'float',
                      'unit': 's',
                      'description_ja': 'ピッチレート PID の積分時間。',
                      'description_en': 'Pitch-rate PID integral time.'},
                  {   'name': 'pid_pitch_td',
                      'type': 'float',
                      'unit': 's',
                      'description_ja': 'ピッチレート PID の微分時間。',
                      'description_en': 'Pitch-rate PID derivative time.'},
                  {   'name': 'pid_yaw_kp',
                      'type': 'float',
                      'unit': 'unitless (gain)',
                      'description_ja': 'ヨーレート PID の比例ゲイン。',
                      'description_en': 'Yaw-rate PID proportional gain.'},
                  {   'name': 'pid_yaw_ti',
                      'type': 'float',
                      'unit': 's',
                      'description_ja': 'ヨーレート PID の積分時間。',
                      'description_en': 'Yaw-rate PID integral time.'},
                  {   'name': 'pid_yaw_td',
                      'type': 'float',
                      'unit': 's',
                      'description_ja': 'ヨーレート PID の微分時間。',
                      'description_en': 'Yaw-rate PID derivative time.'}],
    'tof_diagnostics': [   {   'name': 'timestamp_us',
                               'type': 'int',
                               'unit': 'us',
                               'description_ja': '機体起動基準のマイクロ秒タイムスタンプ。ステータスパケットは '
                                                 'uptime_ms しか持たないため timestamp_us = '
                                                 'uptime_ms * 1000。',
                               'description_en': 'Vehicle boot-relative microsecond '
                                                 'timestamp. The status packet only '
                                                 'carries uptime_ms, so timestamp_us = '
                                                 'uptime_ms * 1000.'},
                           {   'name': 'bottom_range_status',
                               'type': 'int',
                               'unit': 'enum',
                               'description_ja': '下向き ToF の最新サンプルの VL53LX range '
                                                 'status。0 = 有効、254 = 全ターゲット無効、255 = '
                                                 'ターゲットなし、その他はドライバのコード（たとえば 1 = '
                                                 'シグマ不良、2 = 信号不良、4 = 範囲外）。',
                               'description_en': 'VL53LX range status of the latest '
                                                 'downward ToF sample. 0 = valid, 254 '
                                                 '= every target invalid, 255 = no '
                                                 "target, others are the driver's "
                                                 'codes (for example 1 = sigma '
                                                 'failure, 2 = signal failure, 4 = out '
                                                 'of range).'},
                           {   'name': 'bottom_signal_rate',
                               'type': 'float',
                               'unit': 'Mcps',
                               'description_ja': '下向き ToF '
                                                 'の反射信号レート（メガカウント毎秒）。小さいほど反射が弱く（遠い・暗色・斜めの面）、測距が不安定になる。ターゲットなしのとき '
                                                 '0。',
                               'description_en': 'Return signal rate of the downward '
                                                 'ToF in megacounts per second. The '
                                                 'smaller it is, the weaker the '
                                                 'reflection (far, dark or slanted '
                                                 'surface) and the less stable the '
                                                 'range. 0 when there is no target.'},
                           {   'name': 'bottom_ambient_rate',
                               'type': 'float',
                               'unit': 'Mcps',
                               'description_ja': '下向き ToF '
                                                 'の環境光レート（メガカウント毎秒）。日光や強い照明で大きくなり、信号レートに対して大きいと測距が乱れる。',
                               'description_en': 'Ambient light rate of the downward '
                                                 'ToF in megacounts per second. Grows '
                                                 'in sunlight or strong lighting; a '
                                                 'large value against the signal rate '
                                                 'disturbs the range.'},
                           {   'name': 'bottom_sigma_mm',
                               'type': 'float',
                               'unit': 'mm',
                               'description_ja': '下向き ToF '
                                                 'の距離の標準偏差の推定。大きいほど測距の不確かさが大きい。ターゲットなしのとき '
                                                 '0。',
                               'description_en': 'Estimated standard deviation of the '
                                                 'downward ToF range. The larger, the '
                                                 'more uncertain the range. 0 when '
                                                 'there is no target.'},
                           {   'name': 'front_range_status',
                               'type': 'int',
                               'unit': 'enum',
                               'description_ja': '前方 ToF の最新サンプルの VL53LX range '
                                                 'status。0 = 有効、254 = 全ターゲット無効、255 = '
                                                 'ターゲットなし、その他はドライバのコード（たとえば 1 = '
                                                 'シグマ不良、2 = 信号不良、4 = 範囲外）。前方センサが無いときは '
                                                 '0 のまま（有効の意味ではない。sensor_health の bit6 '
                                                 'で有無を判断する）。',
                               'description_en': 'VL53LX range status of the latest '
                                                 'front ToF sample. 0 = valid, 254 = '
                                                 'every target invalid, 255 = no '
                                                 "target, others are the driver's "
                                                 'codes (for example 1 = sigma '
                                                 'failure, 2 = signal failure, 4 = out '
                                                 'of range). Stays 0 when the front '
                                                 'sensor is absent (that does not mean '
                                                 'valid; judge presence by '
                                                 'sensor_health bit6).'},
                           {   'name': 'front_signal_rate',
                               'type': 'float',
                               'unit': 'Mcps',
                               'description_ja': '前方 ToF '
                                                 'の反射信号レート（メガカウント毎秒）。小さいほど反射が弱く（遠い・暗色・斜めの面）、測距が不安定になる。ターゲットなしのとき '
                                                 '0。',
                               'description_en': 'Return signal rate of the front ToF '
                                                 'in megacounts per second. The '
                                                 'smaller it is, the weaker the '
                                                 'reflection (far, dark or slanted '
                                                 'surface) and the less stable the '
                                                 'range. 0 when there is no target.'},
                           {   'name': 'front_ambient_rate',
                               'type': 'float',
                               'unit': 'Mcps',
                               'description_ja': '前方 ToF '
                                                 'の環境光レート（メガカウント毎秒）。日光や強い照明で大きくなり、信号レートに対して大きいと測距が乱れる。',
                               'description_en': 'Ambient light rate of the front ToF '
                                                 'in megacounts per second. Grows in '
                                                 'sunlight or strong lighting; a large '
                                                 'value against the signal rate '
                                                 'disturbs the range.'},
                           {   'name': 'front_sigma_mm',
                               'type': 'float',
                               'unit': 'mm',
                               'description_ja': '前方 ToF '
                                                 'の距離の標準偏差の推定。大きいほど測距の不確かさが大きい。ターゲットなしのとき '
                                                 '0。',
                               'description_en': 'Estimated standard deviation of the '
                                                 'front ToF range. The larger, the '
                                                 'more uncertain the range. 0 when '
                                                 'there is no target.'}],
    'loop_timing': [   {   'name': 'timestamp_us',
                           'type': 'int',
                           'unit': 'us',
                           'description_ja': '機体起動基準のマイクロ秒タイムスタンプ。ステータスパケットは uptime_ms '
                                             'しか持たないため timestamp_us = uptime_ms * '
                                             '1000。',
                           'description_en': 'Vehicle boot-relative microsecond '
                                             'timestamp. The status packet only '
                                             'carries uptime_ms, so timestamp_us = '
                                             'uptime_ms * 1000.'},
                       {   'name': 'imu_cycles',
                           'type': 'int',
                           'unit': 'count',
                           'description_ja': 'ImuTask: 数えた周期の実行開始の回数。',
                           'description_en': 'ImuTask: Wakes counted.'},
                       {   'name': 'imu_period_max_us',
                           'type': 'int',
                           'unit': 'us',
                           'description_ja': 'ImuTask: 連続する 2 回の周期の実行開始の間隔の最大。400 Hz '
                                             'の周期は 2500 us で、約 5000 us なら 400 Hz '
                                             'のティックを 1 つ取りこぼした。',
                           'description_en': 'ImuTask: Longest interval between two '
                                             'wakes. The 400 Hz period is 2500 us; '
                                             'about 5000 us means one 400 Hz tick was '
                                             'missed.'},
                       {   'name': 'imu_late_count',
                           'type': 'int',
                           'unit': 'count',
                           'description_ja': 'ImuTask: 間隔が 1.5 周期（3750 '
                                             'us）を超えた回数（ティックの取りこぼし）。',
                           'description_en': 'ImuTask: Intervals longer than 1.5 '
                                             'periods (3750 us), i.e. missed ticks.'},
                       {   'name': 'imu_busy_max_us',
                           'type': 'int',
                           'unit': 'us',
                           'description_ja': 'ImuTask: '
                                             '実行開始から次の待ちまでの最大（上位タスクに割り込まれた時間を含む）。',
                           'description_en': 'ImuTask: Longest time from a wake to the '
                                             'next wait (preemption by higher-priority '
                                             'tasks included).'},
                       {   'name': 'imu_over_budget_count',
                           'type': 'int',
                           'unit': 'count',
                           'description_ja': 'ImuTask: 処理が 1 周期（2500 us）を超えた周期の数。',
                           'description_en': 'ImuTask: Cycles whose busy time exceeded '
                                             'one period (2500 us).'},
                       {   'name': 'imu_last_late_us',
                           'type': 'int',
                           'unit': 'us',
                           'description_ja': 'ImuTask: 最後に実行開始が遅れた周期の時刻（機体起動基準。0 = '
                                             'まだ無い）。',
                           'description_en': 'ImuTask: Time of the latest late wake '
                                             '(vehicle boot-relative; 0 = none yet).'},
                       {   'name': 'imu_armed_cycles',
                           'type': 'int',
                           'unit': 'count',
                           'description_ja': 'ImuTask: ARM 中に始まった周期の数。',
                           'description_en': 'ImuTask: Cycles that began while armed.'},
                       {   'name': 'imu_armed_period_max_us',
                           'type': 'int',
                           'unit': 'us',
                           'description_ja': 'ImuTask: ARM 中の実行開始の間隔の最大。',
                           'description_en': 'ImuTask: Longest wake interval while '
                                             'armed.'},
                       {   'name': 'imu_armed_late_count',
                           'type': 'int',
                           'unit': 'count',
                           'description_ja': 'ImuTask: ARM 中に遅れた回数。',
                           'description_en': 'ImuTask: Late wakes while armed.'},
                       {   'name': 'imu_armed_busy_max_us',
                           'type': 'int',
                           'unit': 'us',
                           'description_ja': 'ImuTask: ARM 中の処理時間の最大。',
                           'description_en': 'ImuTask: Longest busy time while armed.'},
                       {   'name': 'imu_armed_over_budget_count',
                           'type': 'int',
                           'unit': 'count',
                           'description_ja': 'ImuTask: ARM 中に処理が 1 周期を超えた周期の数。',
                           'description_en': 'ImuTask: Over-budget cycles while '
                                             'armed.'},
                       {   'name': 'control_cycles',
                           'type': 'int',
                           'unit': 'count',
                           'description_ja': 'ControlTask: 数えた周期の実行開始の回数。',
                           'description_en': 'ControlTask: Wakes counted.'},
                       {   'name': 'control_period_max_us',
                           'type': 'int',
                           'unit': 'us',
                           'description_ja': 'ControlTask: 連続する 2 回の周期の実行開始の間隔の最大。400 '
                                             'Hz の周期は 2500 us で、約 5000 us なら 400 Hz '
                                             'のティックを 1 つ取りこぼした。',
                           'description_en': 'ControlTask: Longest interval between '
                                             'two wakes. The 400 Hz period is 2500 us; '
                                             'about 5000 us means one 400 Hz tick was '
                                             'missed.'},
                       {   'name': 'control_late_count',
                           'type': 'int',
                           'unit': 'count',
                           'description_ja': 'ControlTask: 間隔が 1.5 周期（3750 '
                                             'us）を超えた回数（ティックの取りこぼし）。',
                           'description_en': 'ControlTask: Intervals longer than 1.5 '
                                             'periods (3750 us), i.e. missed ticks.'},
                       {   'name': 'control_busy_max_us',
                           'type': 'int',
                           'unit': 'us',
                           'description_ja': 'ControlTask: '
                                             '実行開始から次の待ちまでの最大（上位タスクに割り込まれた時間を含む）。',
                           'description_en': 'ControlTask: Longest time from a wake to '
                                             'the next wait (preemption by '
                                             'higher-priority tasks included).'},
                       {   'name': 'control_over_budget_count',
                           'type': 'int',
                           'unit': 'count',
                           'description_ja': 'ControlTask: 処理が 1 周期（2500 us）を超えた周期の数。',
                           'description_en': 'ControlTask: Cycles whose busy time '
                                             'exceeded one period (2500 us).'},
                       {   'name': 'control_last_late_us',
                           'type': 'int',
                           'unit': 'us',
                           'description_ja': 'ControlTask: 最後に実行開始が遅れた周期の時刻（機体起動基準。0 = '
                                             'まだ無い）。',
                           'description_en': 'ControlTask: Time of the latest late '
                                             'wake (vehicle boot-relative; 0 = none '
                                             'yet).'},
                       {   'name': 'control_armed_cycles',
                           'type': 'int',
                           'unit': 'count',
                           'description_ja': 'ControlTask: ARM 中に始まった周期の数。',
                           'description_en': 'ControlTask: Cycles that began while '
                                             'armed.'},
                       {   'name': 'control_armed_period_max_us',
                           'type': 'int',
                           'unit': 'us',
                           'description_ja': 'ControlTask: ARM 中の実行開始の間隔の最大。',
                           'description_en': 'ControlTask: Longest wake interval while '
                                             'armed.'},
                       {   'name': 'control_armed_late_count',
                           'type': 'int',
                           'unit': 'count',
                           'description_ja': 'ControlTask: ARM 中に遅れた回数。',
                           'description_en': 'ControlTask: Late wakes while armed.'},
                       {   'name': 'control_armed_busy_max_us',
                           'type': 'int',
                           'unit': 'us',
                           'description_ja': 'ControlTask: ARM 中の処理時間の最大。',
                           'description_en': 'ControlTask: Longest busy time while '
                                             'armed.'},
                       {   'name': 'control_armed_over_budget_count',
                           'type': 'int',
                           'unit': 'count',
                           'description_ja': 'ControlTask: ARM 中に処理が 1 周期を超えた周期の数。',
                           'description_en': 'ControlTask: Over-budget cycles while '
                                             'armed.'}],
    'nonfinite': [   {   'name': 'timestamp_us',
                         'type': 'int',
                         'unit': 'us',
                         'description_ja': '機体起動基準のマイクロ秒タイムスタンプ。ステータスパケットは uptime_ms '
                                           'しか持たないため timestamp_us = uptime_ms * 1000。',
                         'description_en': 'Vehicle boot-relative microsecond '
                                           'timestamp. The status packet only carries '
                                           'uptime_ms, so timestamp_us = uptime_ms * '
                                           '1000.'},
                     {   'name': 'checked_cycles',
                         'type': 'int',
                         'unit': 'count',
                         'description_ja': '検査した ARM 中の制御周期の数。',
                         'description_en': 'Armed control cycles checked.'},
                     {   'name': 'detected_cycles',
                         'type': 'int',
                         'unit': 'count',
                         'description_ja': 'どれかの境界に有限でない値があった周期の数。',
                         'description_en': 'Cycles in which any boundary held a '
                                           'non-finite value.'},
                     {   'name': 'estimate_input',
                         'type': 'int',
                         'unit': 'count',
                         'description_ja': '推定値の入力（姿勢・位置・速度・角速度の 13 個）が有限でなかった周期の数。',
                         'description_en': 'Cycles in which the estimate input (13 '
                                           'values) was not finite.'},
                     {   'name': 'setpoint_input',
                         'type': 'int',
                         'unit': 'count',
                         'description_ja': '目標値の入力（パイロットの目標値 5 個と誘導目標 9 '
                                           '個）が有限でなかった周期の数。',
                         'description_en': 'Cycles in which the setpoint input (5 '
                                           'pilot setpoint values and 9 guidance '
                                           'target values) was not finite.'},
                     {   'name': 'control_reference',
                         'type': 'int',
                         'unit': 'count',
                         'description_ja': '制御器の外側ループの出力（rate_ref・angle_ref の 5 '
                                           '個）が有限でなかった周期の数。',
                         'description_en': 'Cycles in which the outer-loop output '
                                           '(rate_ref, angle_ref: 5 values) was not '
                                           'finite.'},
                     {   'name': 'control_output',
                         'type': 'int',
                         'unit': 'count',
                         'description_ja': '制御器の出力（推力とトルク 3 軸の 4 個）が有限でなかった周期の数。',
                         'description_en': 'Cycles in which the controller output '
                                           '(thrust and 3 torques: 4 values) was not '
                                           'finite.'},
                     {   'name': 'mixer_output',
                         'type': 'int',
                         'unit': 'count',
                         'description_ja': 'ミキサの出力（上下限の前の 4 モータの duty）が有限でなかった周期の数。',
                         'description_en': 'Cycles in which the mixer output (4 duties '
                                           'before the limits) was not finite.'},
                     {   'name': 'motor_command',
                         'type': 'int',
                         'unit': 'count',
                         'description_ja': 'モータへ渡す直前の duty が有限でなかった周期の数（そのモータには 0 '
                                           'を渡す）。',
                         'description_en': 'Cycles in which a duty about to go to a '
                                           'motor was not finite (that motor gets 0).'},
                     {   'name': 'first_us',
                         'type': 'int',
                         'unit': 'us',
                         'description_ja': '最初の検出の時刻（機体起動基準。0 = まだ無い）。',
                         'description_en': 'Time of the first detection (vehicle '
                                           'boot-relative; 0 = none yet).'},
                     {   'name': 'first_stage',
                         'type': 'int',
                         'unit': 'enum',
                         'description_ja': '最初の検出の境界（0 = estimate_input、1 = '
                                           'setpoint_input、2 = control_reference、3 = '
                                           'control_output、4 = mixer_output、5 = '
                                           'motor_command、255 = まだ無い）。',
                         'description_en': 'Boundary of the first detection (0 = '
                                           'estimate_input, 1 = setpoint_input, 2 = '
                                           'control_reference, 3 = control_output, 4 = '
                                           'mixer_output, 5 = motor_command, 255 = '
                                           'none yet).'}],
    'link_health': [   {   'name': 'timestamp_us',
                           'type': 'int',
                           'unit': 'us',
                           'description_ja': '機体起動基準のマイクロ秒タイムスタンプ。ステータスパケットは uptime_ms '
                                             'しか持たないため timestamp_us = uptime_ms * '
                                             '1000。',
                           'description_en': 'Vehicle boot-relative microsecond '
                                             'timestamp. The status packet only '
                                             'carries uptime_ms, so timestamp_us = '
                                             'uptime_ms * 1000.'},
                       {   'name': 'log_stream_overflow',
                           'type': 'int',
                           'unit': 'count',
                           'description_ja': 'log_stream リングが落とした 400 Hz サンプル数（Data '
                                             'Stream が間に合って取り出せなかった）。0 でなければ 400 Hz '
                                             'ストリームに seq の飛びがある。',
                           'description_en': '400 Hz samples the log_stream ring '
                                             'dropped (the Data Stream did not drain '
                                             'it in time). When not 0 the 400 Hz '
                                             'streams have seq gaps.'},
                       {   'name': 'send_drops',
                           'type': 'int',
                           'unit': 'count',
                           'description_ja': 'sendto の失敗数（機体の送信側の数え方。PC '
                                             'は通し番号の飛びとして欠落を見る）。',
                           'description_en': 'sendto failures counted on the vehicle '
                                             '(the PC sees the loss as a sequence '
                                             'jump).'},
                       {   'name': 'entry_drops',
                           'type': 'int',
                           'unit': 'count',
                           'description_ja': '統合パケットが満杯で棄却したエントリ数。0 '
                                             'でなければ一部のストリームにサンプルが抜けている。',
                           'description_en': 'Entries the unified packet refused '
                                             'because it was full. When not 0 some '
                                             'stream is missing samples.'},
                       {   'name': 'text_dropped_lines',
                           'type': 'int',
                           'unit': 'count',
                           'description_ja': 'テキストログ用リングが断った行数の合計（正確。text_log の '
                                             'dropped_before の総和より大きいことがある: 1 行が運べる数は '
                                             '255 まで）。',
                           'description_en': 'Total of text lines the text-log ring '
                                             'refused (exact; can exceed the sum of '
                                             'text_log.dropped_before, which one line '
                                             'carries up to 255).'}],
    'text_log': [   {   'name': 'timestamp_us',
                        'type': 'int',
                        'unit': 'us',
                        'description_ja': '行がログシンクに入った機体起動基準のマイクロ秒時刻（他のストリームと同じ時計。32 '
                                          'ビットで巻き戻る）。 '
                                          '行の順序はパケットの通し番号とパケット内の順序で復元済みで、時刻は同値の連続を含みうる。',
                        'description_en': 'Vehicle boot-relative microsecond time at '
                                          'which the line entered the log sink (the '
                                          'same clock as the other streams; 32 bits, '
                                          'wraps). The order of the rows is restored '
                                          'from the packet sequence and the order '
                                          'inside the packet; consecutive equal times '
                                          'are possible.'},
                    {   'name': 'truncated',
                        'type': 'int',
                        'unit': '0/1',
                        'description_ja': '1 は行が機体で 1 行の上限（384 '
                                          'バイト）に切り詰められたこと（切った行も改行で終わる）。',
                        'description_en': '1 when the vehicle cut the line to its '
                                          'limit of 384 bytes (a cut line still ends '
                                          'with a newline).'},
                    {   'name': 'dropped_before',
                        'type': 'int',
                        'unit': 'count',
                        'description_ja': 'この行の直前に機体のログシンクが断った（満杯で入れなかった）行数。0 '
                                          '以外のとき、その位置で行が抜けている。255 で飽和する（正確な合計は '
                                          'link_health.text_dropped_lines）。',
                        'description_en': "Lines the vehicle's log sink refused (ring "
                                          'full) just before this line. When not 0 '
                                          'lines are missing at this place. Saturates '
                                          'at 255 (the exact total is '
                                          'link_health.text_dropped_lines).'},
                    {   'name': 'text',
                        'type': 'str',
                        'unit': 'text',
                        'description_ja': 'ESP_LOG の 1 行（末尾の改行を除く。「I (12345) Tag: '
                                          'message」の形。括弧内は機体のミリ秒）。 UTF-8 '
                                          'として読めないバイトは置換文字になる。',
                        'description_en': 'One ESP_LOG line without its trailing '
                                          'newline, as "I (12345) Tag: message" (the '
                                          'number in parentheses is vehicle '
                                          'milliseconds). Bytes that are not UTF-8 '
                                          'become replacement characters.'}],
    'eskf_cov': [   {   'name': 'timestamp_us',
                        'type': 'int',
                        'unit': 'us',
                        'description_ja': '機体起動基準のマイクロ秒タイムスタンプ。',
                        'description_en': 'Vehicle boot-relative microsecond '
                                          'timestamp.'},
                    {   'name': 'p_pos_x',
                        'type': 'float',
                        'unit': 'm^2',
                        'description_ja': 'ESKF 共分散行列 P の対角成分、位置 X の分散。',
                        'description_en': 'ESKF covariance matrix P diagonal entry, '
                                          'position-X variance.'},
                    {   'name': 'p_pos_y',
                        'type': 'float',
                        'unit': 'm^2',
                        'description_ja': 'ESKF 共分散行列 P の対角成分、位置 Y の分散。',
                        'description_en': 'ESKF covariance matrix P diagonal entry, '
                                          'position-Y variance.'},
                    {   'name': 'p_pos_z',
                        'type': 'float',
                        'unit': 'm^2',
                        'description_ja': 'ESKF 共分散行列 P の対角成分、位置 Z の分散。',
                        'description_en': 'ESKF covariance matrix P diagonal entry, '
                                          'position-Z variance.'},
                    {   'name': 'p_vel_x',
                        'type': 'float',
                        'unit': '(m/s)^2',
                        'description_ja': 'ESKF 共分散行列 P の対角成分、速度 X の分散。',
                        'description_en': 'ESKF covariance matrix P diagonal entry, '
                                          'velocity-X variance.'},
                    {   'name': 'p_vel_y',
                        'type': 'float',
                        'unit': '(m/s)^2',
                        'description_ja': 'ESKF 共分散行列 P の対角成分、速度 Y の分散。',
                        'description_en': 'ESKF covariance matrix P diagonal entry, '
                                          'velocity-Y variance.'},
                    {   'name': 'p_vel_z',
                        'type': 'float',
                        'unit': '(m/s)^2',
                        'description_ja': 'ESKF 共分散行列 P の対角成分、速度 Z の分散。',
                        'description_en': 'ESKF covariance matrix P diagonal entry, '
                                          'velocity-Z variance.'},
                    {   'name': 'p_att_x',
                        'type': 'float',
                        'unit': 'rad^2',
                        'description_ja': 'ESKF 共分散行列 P の対角成分、姿勢誤差角 X の分散。',
                        'description_en': 'ESKF covariance matrix P diagonal entry, '
                                          'attitude-error-angle-X variance.'},
                    {   'name': 'p_att_y',
                        'type': 'float',
                        'unit': 'rad^2',
                        'description_ja': 'ESKF 共分散行列 P の対角成分、姿勢誤差角 Y の分散。',
                        'description_en': 'ESKF covariance matrix P diagonal entry, '
                                          'attitude-error-angle-Y variance.'},
                    {   'name': 'p_att_z',
                        'type': 'float',
                        'unit': 'rad^2',
                        'description_ja': 'ESKF 共分散行列 P の対角成分、姿勢誤差角 Z の分散。',
                        'description_en': 'ESKF covariance matrix P diagonal entry, '
                                          'attitude-error-angle-Z variance.'},
                    {   'name': 'p_bg_x',
                        'type': 'float',
                        'unit': '(rad/s)^2',
                        'description_ja': 'ESKF 共分散行列 P の対角成分、ジャイロバイアス X の分散。',
                        'description_en': 'ESKF covariance matrix P diagonal entry, '
                                          'gyro-bias-X variance.'},
                    {   'name': 'p_bg_y',
                        'type': 'float',
                        'unit': '(rad/s)^2',
                        'description_ja': 'ESKF 共分散行列 P の対角成分、ジャイロバイアス Y の分散。',
                        'description_en': 'ESKF covariance matrix P diagonal entry, '
                                          'gyro-bias-Y variance.'},
                    {   'name': 'p_bg_z',
                        'type': 'float',
                        'unit': '(rad/s)^2',
                        'description_ja': 'ESKF 共分散行列 P の対角成分、ジャイロバイアス Z の分散。',
                        'description_en': 'ESKF covariance matrix P diagonal entry, '
                                          'gyro-bias-Z variance.'},
                    {   'name': 'p_ba_x',
                        'type': 'float',
                        'unit': '(m/s^2)^2',
                        'description_ja': 'ESKF 共分散行列 P の対角成分、加速度バイアス X の分散。',
                        'description_en': 'ESKF covariance matrix P diagonal entry, '
                                          'accel-bias-X variance.'},
                    {   'name': 'p_ba_y',
                        'type': 'float',
                        'unit': '(m/s^2)^2',
                        'description_ja': 'ESKF 共分散行列 P の対角成分、加速度バイアス Y の分散。',
                        'description_en': 'ESKF covariance matrix P diagonal entry, '
                                          'accel-bias-Y variance.'},
                    {   'name': 'p_ba_z',
                        'type': 'float',
                        'unit': '(m/s^2)^2',
                        'description_ja': 'ESKF 共分散行列 P の対角成分、加速度バイアス Z の分散。',
                        'description_en': 'ESKF covariance matrix P diagonal entry, '
                                          'accel-bias-Z variance.'}],
    'truth': [   {   'name': 'timestamp_us',
                     'type': 'int',
                     'unit': 'us',
                     'description_ja': 'シミュレータの仮想時計によるマイクロ秒タイムスタンプ。',
                     'description_en': "Microsecond timestamp from the simulator's "
                                       'virtual clock.'},
                 {   'name': 'pos_x',
                     'type': 'float',
                     'unit': 'm',
                     'description_ja': '物理モデルの真の位置 X（NED 座標系）。',
                     'description_en': 'Physics-model ground-truth position X (NED '
                                       'frame).'},
                 {   'name': 'pos_y',
                     'type': 'float',
                     'unit': 'm',
                     'description_ja': '物理モデルの真の位置 Y（NED 座標系）。',
                     'description_en': 'Physics-model ground-truth position Y (NED '
                                       'frame).'},
                 {   'name': 'pos_z',
                     'type': 'float',
                     'unit': 'm',
                     'description_ja': '物理モデルの真の位置 Z（NED 座標系、下向き正）。',
                     'description_en': 'Physics-model ground-truth position Z (NED '
                                       'frame, positive down).'},
                 {   'name': 'quat_w',
                     'type': 'float',
                     'unit': 'unitless',
                     'description_ja': '物理モデルの真の姿勢クォータニオン実部 w。',
                     'description_en': 'Physics-model ground-truth attitude quaternion '
                                       'real part w.'},
                 {   'name': 'quat_x',
                     'type': 'float',
                     'unit': 'unitless',
                     'description_ja': '物理モデルの真の姿勢クォータニオン虚部 x。',
                     'description_en': 'Physics-model ground-truth attitude quaternion '
                                       'imaginary part x.'},
                 {   'name': 'quat_y',
                     'type': 'float',
                     'unit': 'unitless',
                     'description_ja': '物理モデルの真の姿勢クォータニオン虚部 y。',
                     'description_en': 'Physics-model ground-truth attitude quaternion '
                                       'imaginary part y.'},
                 {   'name': 'quat_z',
                     'type': 'float',
                     'unit': 'unitless',
                     'description_ja': '物理モデルの真の姿勢クォータニオン虚部 z。',
                     'description_en': 'Physics-model ground-truth attitude quaternion '
                                       'imaginary part z.'},
                 {   'name': 'vel_x',
                     'type': 'float',
                     'unit': 'm/s',
                     'description_ja': '物理モデルの真の速度 X（NED 座標系）。',
                     'description_en': 'Physics-model ground-truth velocity X (NED '
                                       'frame).'},
                 {   'name': 'vel_y',
                     'type': 'float',
                     'unit': 'm/s',
                     'description_ja': '物理モデルの真の速度 Y（NED 座標系）。',
                     'description_en': 'Physics-model ground-truth velocity Y (NED '
                                       'frame).'},
                 {   'name': 'vel_z',
                     'type': 'float',
                     'unit': 'm/s',
                     'description_ja': '物理モデルの真の速度 Z（NED 座標系、下向き正）。',
                     'description_en': 'Physics-model ground-truth velocity Z (NED '
                                       'frame, positive down).'},
                 {   'name': 'rate_x',
                     'type': 'float',
                     'unit': 'rad/s',
                     'description_ja': '物理モデルの真の角速度 X（機体座標系）。',
                     'description_en': 'Physics-model ground-truth angular rate X '
                                       '(body frame).'},
                 {   'name': 'rate_y',
                     'type': 'float',
                     'unit': 'rad/s',
                     'description_ja': '物理モデルの真の角速度 Y（機体座標系）。',
                     'description_en': 'Physics-model ground-truth angular rate Y '
                                       '(body frame).'},
                 {   'name': 'rate_z',
                     'type': 'float',
                     'unit': 'rad/s',
                     'description_ja': '物理モデルの真の角速度 Z（機体座標系）。',
                     'description_en': 'Physics-model ground-truth angular rate Z '
                                       '(body frame).'}],
    'events': [   {   'name': 'timestamp_us',
                      'type': 'int',
                      'unit': 'us',
                      'description_ja': 'シミュレータの仮想時計によるマイクロ秒タイムスタンプ。',
                      'description_en': "Microsecond timestamp from the simulator's "
                                        'virtual clock.'},
                  {   'name': 'event',
                      'type': 'str',
                      'unit': 'n/a',
                      'description_ja': '事象名（シナリオ入力: モード切替・ステップ入力等）。',
                      'description_en': 'Event name (scenario input: mode switch, step '
                                        'input, etc.).'},
                  {   'name': 'value',
                      'type': 'str',
                      'unit': 'n/a',
                      'description_ja': '事象の値（自由形式の文字列。数値の場合も文字列化して記録）。',
                      'description_en': 'Event value (free-form string; numeric values '
                                        'are stringified).'}]}


def schema_for(stream_names):
    """Build a schema.json-compatible dict for the given stream names.

    Args:
        stream_names: iterable of stream names to include -- normally
            the streams actually present in one bundle, which may be
            fewer than the full STREAMS set (e.g. a bundle with no
            magnetometer data has no 'mag' stream). Names not found in
            STREAMS are silently skipped.

    Returns:
        {'format': FORMAT, 'version': VERSION, 'streams': {name: {file,
        source, nominal_rate_hz, required, columns}}} where columns is
        the list of per-column metadata dicts from _COLUMN_META.

    渡されたストリーム名から schema.json 相当の dict を作る。

    引数 stream_names は通常、そのバンドルに実際に存在するストリーム
    （STREAMS 全体より少ないことがある。例: 地磁気センサ無しのバンドル
    には 'mag' が無い）。STREAMS に無い名前は黙って無視する。
    """
    streams = {}
    for name in stream_names:
        if name not in STREAMS:
            continue
        info = STREAMS[name]
        streams[name] = {
            'file': info['file'],
            'source': info['source'],
            'nominal_rate_hz': info['nominal_rate_hz'],
            'required': info['required'],
            'columns': _COLUMN_META[name],
        }
    return {'format': FORMAT, 'version': VERSION, 'streams': streams}
