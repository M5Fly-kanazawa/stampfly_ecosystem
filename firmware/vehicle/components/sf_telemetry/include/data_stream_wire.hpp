/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file data_stream_wire.hpp
 * @brief Data Stream wire format — WIRE-COMPATIBLE with the proven
 *        firmware/vehicle 400Hz UDP log protocol, so the existing PC tooling
 *        (`sf log wifi` → tools/log_analyzer/udp_capture.py → `sf log viz`)
 *        works unchanged on vehicle.
 *        Data Stream の電文定義 — 実証済み firmware/vehicle の 400Hz UDP ログ
 *        プロトコルと「電文互換」。既存の PC ツール（`sf log wifi` →
 *        udp_capture.py → `sf log viz`）が vehicle でも無改造で動く。
 *
 * Protocol summary (SSOT shared with tools/log_analyzer/udp_capture.py):
 *   - vehicle binds UDP port 8890; the PC sends 1-byte commands:
 *     0xF0 START (the sender address becomes the stream client),
 *     0xF1 STOP, 0xF2 HEARTBEAT (vehicle auto-stops after 5 s silence).
 *   - Unified packet 0x50, sent at 50 Hz, batches 8 control cycles (400 Hz):
 *       [Header 4B][ImuEskf 80B x8][PosVel 28B x8][RateRef 6B x8]
 *       [entry_count 1B][SensorEntry...][XOR checksum 1B]
 *     SensorEntry = [sensor_id 1B][data_size 1B][payload data_size B].
 *   - Status packet 0x4F (60B) at 1 Hz: battery (V+mA), state, rate-PID gains, vehicle ID.
 *   - XOR checksum over every preceding byte of the datagram.
 *
 * This header is dependency-free (cstdint/cstring + LogStreamSample) so the
 * packing layer is verifiable by the HOST unit tests (test_main.cpp) — the
 * byte layout is asserted against udp_capture.py's struct formats.
 * 本ヘッダは依存フリー（cstdint/cstring + LogStreamSample）で、パッキング層を
 * ホスト単体テスト（test_main.cpp）で検証できる — バイトレイアウトは
 * udp_capture.py の struct フォーマットと突き合わせて assert される。
 *
 * @design requirements.md §7 — Data Stream（解析用・全レート・UDP）       [OK]
 * @design architecture.md §5 — ログフロー: Data Stream                    [OK]
 */

#pragma once

#include <cstdint>
#include <cstring>

#include "data_types.hpp"   // LogStreamSample

namespace sf {
namespace datastream {

// =============================================================================
// Protocol constants (must match udp_capture.py)
// プロトコル定数（udp_capture.py と一致必須）
// =============================================================================

inline constexpr uint16_t kUdpLogPort   = 8890;
inline constexpr uint8_t  kCmdStartLog  = 0xF0;
inline constexpr uint8_t  kCmdStopLog   = 0xF1;
inline constexpr uint8_t  kCmdHeartbeat = 0xF2;
inline constexpr uint32_t kHeartbeatTimeoutMs = 5000;

inline constexpr uint8_t kPktControl   = 0x42;  // pilot stick input (50Hz entry)
inline constexpr uint8_t kPktFlow      = 0x43;
inline constexpr uint8_t kPktTofBottom = 0x44;
inline constexpr uint8_t kPktBaro      = 0x45;
inline constexpr uint8_t kPktMag       = 0x46;
inline constexpr uint8_t kPktCtrlRef   = 0x48;  // outer-loop refs + duty (50Hz entry)
// NOTE: 0x49 is NOT free -- tools/log_analyzer/udp_capture.py already reserves
// it as PKT_ESKF_PDIAG (64B ESKF P-diagonal, unimplemented by any firmware
// today but present in its SAMPLE_INFO decode table). Using 0x49 here would
// make an old/new udp_capture.py silently mis-decode this 64B duty payload as
// P-diagonal covariance floats (both entries happen to be 64B). 0x4A is the
// next free id after the existing 0x40-0x49/0x4F block.
// 注意: 0x49 は空きではない -- udp_capture.py が PKT_ESKF_PDIAG（64B ESKF
// P対角、現行ファームは未実装だが SAMPLE_INFO デコード表には存在）として
// 既に予約済み。ここで 0x49 を使うと udp_capture.py がこの 64B duty
// ペイロードを P対角共分散として誤デコードしてしまう（両方たまたま64B）。
// 0x4A は既存の 0x40-0x49/0x4F ブロックの次に空いている id。
inline constexpr uint8_t kPktDuty400   = 0x4A;  // 400Hz motor duty (8 samples/entry)
inline constexpr uint8_t kPktCtrlOutput400 = 0x4B;  // 400Hz commanded thrust+torque,
                                                     // pre-mixer (8 samples/entry)
inline constexpr uint8_t kPktFlightPhase400 = 0x4C;  // 400Hz flight state + flip phase/result/angle
                                                      // (8 samples/entry)
inline constexpr uint8_t kPktFlightFlags    = 0x4D;  // 50Hz pilot buttons + pre-arm/flip readiness
                                                      // flags and block reasons
inline constexpr uint8_t kPktAttitudeLoop200 = 0x4E;  // 200Hz attitude/rate cascade trace
                                                       // (4 samples/entry, every 2nd control cycle)
inline constexpr uint8_t kPktStatus    = 0x4F;  // standalone 1Hz packet
inline constexpr uint8_t kPktUnified   = 0x50;  // 50Hz batched packet

/// 8 control cycles (400 Hz) per unified packet → 50 sendto()/s, ≈48 KB/s.
/// The packet rate, not the sample rate, is what the WiFi stack pays for —
/// this is the bandwidth design proven on firmware/vehicle.
/// 統合パケット1個 = 制御8周期（400Hz）→ 50 sendto()/s ≈ 48KB/s。WiFi スタックの
/// コストはサンプルレートでなく「パケットレート」— firmware/vehicle で実証済みの
/// 帯域設計。
inline constexpr int    kSamplesPerPacket = 8;

/// The attitude-loop trace entry (kPktAttitudeLoop200) carries every 2nd control cycle:
/// 200 Hz, 4 samples per packet. Sample k pairs with batch index kAttitudeLoopFirstIndex +
/// k * kAttitudeLoopStride (1, 3, 5, 7), i.e. the SECOND cycle of each pair. 400 Hz would
/// need 8 x 40 B = 320 B per packet, more than the headroom left under the datagram cap
/// (see kUnifiedMaxSize), so 200 Hz is the highest rate that fits.
/// 姿勢ループ・トレースのエントリ（kPktAttitudeLoop200）は制御 2 周期に 1 回: 200 Hz、
/// パケットあたり 4 サンプル。サンプル k はバッチ index 1+2k（1, 3, 5, 7）= 各ペアの
/// 「2 周期目」と対応する。400 Hz だと 8 x 40 B = 320 B/パケットでデータグラム上限の
/// 余白（kUnifiedMaxSize 参照）を超えるため、収まる最高レートは 200 Hz。
inline constexpr int    kAttitudeLoopSamplesPerPacket = 4;
inline constexpr int    kAttitudeLoopStride           = 2;
inline constexpr int    kAttitudeLoopFirstIndex       = 1;

/// Datagram size cap. The legacy firmware used 1024, but delivering EVERY flow
/// sample (2 entries/packet at 100Hz) pushed the typical payload to ~1040B and
/// the LAST entry (mag, 18B) was silently rejected on every packet — measured
/// on hardware as "Mag: 0 samples". 1200 left ~160B of entry headroom.
/// Raised to 1300 when the 400Hz duty entry (kPktDuty400) was added: fixed
/// part 916B (header+ImuEskf+PosVel+RateRef blocks) + entry_count 1B + duty
/// entry 66B (2B [id][size] + 64B payload) = 983B, leaving ~130B for the
/// other sensor entries (control 22B, ctrl_ref 32B, flow/tof/baro/mag ~70B
/// combined) that used to fit in the old 1200B cap — and still ~170B of
/// headroom under the WiFi MTU (1472) and the PC capture buffer (2048).
/// データグラム上限。旧ファームは 1024 だったが、フロー全量配送（100Hz で 1 パケット
/// 2 エントリ）で典型ペイロードが ~1040B となり、最後に積む mag（18B）が毎パケット
/// 黙って弾かれた — 実機計測で「Mag: 0 サンプル」。1200 でエントリ余白 ~160B。
/// 400Hz duty エントリ（kPktDuty400）追加に伴い 1300 へ引き上げ: 固定部 916B
/// （ヘッダ+ImuEskf+PosVel+RateRefブロック）+ entry_count 1B + duty エントリ
/// 66B（[id][size] 2B + payload 64B）= 983B、旧 1200B 上限に収まっていた
/// 他のセンサエントリ（control 22B、ctrl_ref 32B、flow/tof/baro/mag 計 ~70B）用に
/// ~130B、さらに WiFi MTU（1472）・PC 受信バッファ（2048）に対して ~170B の
/// 余白を残す。
/// 400Hz control_output エントリ（kPktCtrlOutput400）追加に伴い 1400 へ再度
/// 引き上げ: 前回の典型合計 1107B + 新エントリ 130B（[id][size] 2B + payload
/// 128B = float4 × 8サンプル）= 1237B、旧 1300B 上限に対して ~63B しか余白が
/// 無かったため、WiFi MTU（1472）・PC 受信バッファ（2048）に対する余白を
/// ~163B に戻す。
/// Raised from 1400 to 1472 when the 200 Hz attitude-loop entry (kPktAttitudeLoop200) was
/// added: the worst-case packet before it is 1285 B (host test wire_unified_worst_case_fits),
/// the new entry adds 2 + 4 x 40 = 162 B -> 1447 B. 1472 = 1500 (Ethernet/WiFi MTU) - 20 (IP)
/// - 8 (UDP): the largest datagram that is not IP-fragmented, and still under the PC capture
/// buffer (2048). Headroom after the change: 25 B.
/// 200 Hz 姿勢ループ・エントリ（kPktAttitudeLoop200）追加に伴い 1400 から 1472 へ引き上げ:
/// 追加前の最悪ケースは 1285 B（ホスト試験 wire_unified_worst_case_fits）、新エントリは
/// 2 + 4 x 40 = 162 B で合計 1447 B。1472 = 1500（MTU）- 20（IP）- 8（UDP）= IP 分割されない
/// 最大データグラムで、PC 受信バッファ（2048）にも収まる。変更後の余白は 25 B。
inline constexpr size_t kUnifiedMaxSize   = 1472;

// Quantization scales (PC side divides by these to restore physical units)
// 量子化スケール（PC 側はこれで割って物理量に復元する）
inline constexpr float kBiasScale    = 10000.0f;  // int16 = value × 10000
inline constexpr float kRateRefScale = 1000.0f;   // int16 = value × 1000
inline constexpr float kAngleRefScale = 10000.0f; // int16 = value × 10000
inline constexpr float kDutyScale     = 65535.0f; // uint16 = duty(0..1) × 65535
inline constexpr float kFlipPhiScale  = 1000.0f;  // int16 = flip rotation angle [rad] × 1000
inline constexpr float kTraceRateScale   = 5000.0f;     // int16 = attitude-PID term [rad/s] × 5000 (±6.55 rad/s, 0.2 mrad/s step)
inline constexpr float kTraceTorqueScale = 4000000.0f;  // int16 = rate-PID torque [Nm] × 4e6 (±8.19 mNm, 0.25 µNm step)

// WireFlightFlags::pilot_buttons bits (transmitter flags byte, mirrors PilotRequest)
// WireFlightFlags::pilot_buttons のビット（送信機 flags バイト、PilotRequest を写す）
inline constexpr uint8_t kPilotButtonArm  = 0x01;   // ARM switch   / ARM スイッチ
inline constexpr uint8_t kPilotButtonFlip = 0x02;   // FLIP button  / FLIP ボタン

// WireFlightFlags::status_flags bits (controller + system status facts)
// WireFlightFlags::status_flags のビット（制御器・システム状態の事実）
inline constexpr uint8_t kFlagFlipReady          = 0x01;   // ControllerStatus.flip_ready
inline constexpr uint8_t kFlagAttitudeMismatch   = 0x02;   // SystemStatus.attitude_mismatch
inline constexpr uint8_t kFlagAttitudeVerified   = 0x04;   // SystemStatus.attitude_verified

// =============================================================================
// Wire structs (packed; little-endian on both ESP32 and the host PC)
// 電文構造体（packed。ESP32 もホスト PC もリトルエンディアン）
// =============================================================================

#pragma pack(push, 1)

/// Common packet header — udp_capture.py FMT_HEADER '<B H B'
struct WireHeader {
    uint8_t  packet_id;
    uint16_t sequence;      // per-type rolling counter (loss detection) / 種別毎の欠落検出カウンタ
    uint8_t  sample_count;
};
static_assert(sizeof(WireHeader) == 4, "wire drift");

/// 400Hz IMU + estimator sample — FMT_IMU_ESKF '<I 3f 3f 3f 3f 4f 3h 3h' (80B)
struct WireImuEskf {
    uint32_t timestamp_us;
    float    gyro[3];        // [rad/s] estimator-input gyro    / 推定器入力ジャイロ
    float    accel[3];       // [m/s²]
    float    gyro_raw[3];    // [rad/s] pre-filter raw (vehicle has no IMU LPF,
                             // so raw == filtered — sent for wire compatibility)
                             // フィルタ前生値（vehicle は IMU LPF なしのため
                             // raw == filtered。電文互換のため両方送る）
    float    accel_raw[3];   // [m/s²]
    float    quat[4];        // [w,x,y,z]
    int16_t  gyro_bias[3];   // value × 10000 [rad/s]
    int16_t  accel_bias[3];  // value × 10000 [m/s²]
};
static_assert(sizeof(WireImuEskf) == 80, "wire drift");

/// 400Hz position/velocity sample — FMT_POS_VEL '<I 3f 3f' (28B)
struct WirePosVel {
    uint32_t timestamp_us;
    float    pos[3];   // NED [m]
    float    vel[3];   // NED [m/s]
};
static_assert(sizeof(WirePosVel) == 28, "wire drift");

/// 400Hz inner-loop rate reference — FMT_RATE_REF '<3h' (6B, no timestamp:
/// the PC pairs it with the same-index ImuEskf sample)
/// 内側ループ角速度目標（6B、時刻なし: PC 側が同 index の ImuEskf と対にする）
struct WireRateRef {
    int16_t rate_ref[3];   // value × 1000 [rad/s] R,P,Y
};
static_assert(sizeof(WireRateRef) == 6, "wire drift");

/// 400Hz motor duty sample — the actual PLANT INPUT for rate-loop system
/// identification (`sf sysid fit`). One kPktDuty400 ENTRY carries
/// kSamplesPerPacket (8) of these (64B total payload), paired by INDEX with
/// the same-cycle ImuEskf/RateRef samples above — exactly like WireRateRef,
/// but appended via UnifiedPacketBuilder::addEntry() (variable, [id][size]
/// framed) rather than written unconditionally by begin(), because unlike
/// rate_ref this entry did not exist on older firmware. Recording the real
/// duty means `sf sysid fit` no longer has to reconstruct the plant input as
/// Kp*(rate_ref-gyro) from an assumed/typed-in Kp — it reads what the mixer
/// actually sent, correct even if Kp was mistyped, changed mid-flight
/// (autotune/gain-schedule), or the duty saturated. A parser that does not
/// know entry id 0x4A simply skips it via the [id][size] framing (see
/// udp_capture.py parse_packet()) and falls back to the Kp reconstruction.
/// 400Hz モータduty サンプル — レートループ同定（`sf sysid fit`）の「実際の
/// プラント入力」。kPktDuty400 の1エントリに kSamplesPerPacket（8）個分
/// （payload計64B）を積み、上の ImuEskf/RateRef と同じ index で対応させる
/// （WireRateRef と同じ考え方）。ただし rate_ref と違い旧ファームには存在し
/// なかったため、begin() が無条件で書く固定ブロックではなく
/// UnifiedPacketBuilder::addEntry()（[id][size] 可変枠）で追加する。実際の
/// duty を記録すれば、`sf sysid fit` は Kp*(rate_ref−gyro) という「仮定した
/// Kp からの再構成」に頼らずに済む — Kp の入力ミス・飛行中のゲイン変更
/// （自動チューニング・ゲインスケジューリング）・duty の飽和があっても
/// 正しい。0x4A を判別できないパーサは [id][size] 枠組みで単純にスキップし
/// （udp_capture.py の parse_packet() 参照）、Kp再構成にフォールバックする。
struct WireDuty400 {
    uint16_t duty[4];   // FR, RR, RL, FL — value × kDutyScale (duty 0..1)
};
static_assert(sizeof(WireDuty400) == 8, "wire drift");

/// 400Hz commanded thrust+torque sample — the PRE-MIXER control command
/// (`control_output` topic: `ControlOutput.thrust`/`.torque`), i.e. what the
/// controller asked for before the mixer (legacy linear on firmware/workshop,
/// physical B^-1 + nonlinear motor curve on firmware/vehicle) turned it into
/// per-motor duty. One kPktCtrlOutput400 ENTRY carries kSamplesPerPacket (8)
/// of these (128B total payload), paired by INDEX with the same-cycle
/// ImuEskf/RateRef/Duty400 samples — same convention as WireDuty400.
/// Reading this directly lets `sf sysid fit`/`rate-fit` identify G_p(s)
/// without knowing which mixer flew (no --mixer selection, no nonlinear
/// duty->thrust inversion) -- see docs/events/sci_tutorial_2026 rate-sysid
/// design memo, 2026-09-09. Comparing this against the duty-reconstructed
/// actual torque (WireDuty400 + the real motor curve) also gives the mixer's
/// static gain error `c` as a diagnostic, entirely from logged data. Floats,
/// not quantized (unlike duty's fixed [0,1] range, thrust/torque have no
/// natural fixed scale to quantize against without risking silent clipping).
/// 400Hz 指令推力＋トルクサンプル — ミキサー手前の制御指令（`control_output`
/// トピック: `ControlOutput.thrust`/`.torque`）。コントローラがミキサー
/// （firmware/workshop の単純線形、firmware/vehicle の物理B^-1＋非線形モータ
/// 曲線）に渡す前に「これだけ出してほしい」と要求した値そのもの。
/// kPktCtrlOutput400 の1エントリに kSamplesPerPacket（8）個分（payload計
/// 128B）を積み、上の ImuEskf/RateRef/Duty400 と同じ index で対応させる
/// （WireDuty400 と同じ考え方）。これを直接読めば `sf sysid fit`/`rate-fit`
/// はどのミキサーで飛んだかを判別せずに（--mixer選択も非線形duty->thrust逆算も
/// 不要に）G_p(s) を同定できる — 2026-09-09 のレート同定設計メモ参照。
/// duty から逆算した実トルク（WireDuty400 ＋ 実モータ曲線）と突き合わせれば、
/// ログだけからミキサーの静的ゲイン誤差 `c` を診断値として求められる。duty の
/// ような固定 [0,1] レンジが無く量子化すると黙ってクリップする恐れがあるため
/// float のまま積む（量子化しない）。
struct WireControlOutput400 {
    float thrust;      // [N] commanded total thrust
    float torque[3];   // [Nm] commanded body torque R, P, Y
};
static_assert(sizeof(WireControlOutput400) == 16, "wire drift");

/// 400Hz flight-state / flip-sequencer sample — lets a flip be reconstructed
/// phase by phase at full rate (status.csv carries flight_state at only 1 Hz,
/// so state transitions were known only to +-1 s). One kPktFlightPhase400 ENTRY
/// carries kSamplesPerPacket (8) of these (40B total payload), paired by INDEX
/// with the same-cycle ImuEskf samples — same convention as WireDuty400. A
/// parser that does not know entry id 0x4C skips it via the [id][size] framing.
/// 400Hz 飛行状態/フリップ列生成器サンプル — フリップをフェーズ単位で全レートに
/// 再構成できるようにする（status.csv の flight_state は 1Hz のみで、状態遷移は
/// ±1 s の精度しか分からなかった）。kPktFlightPhase400 の1エントリに
/// kSamplesPerPacket（8）個分（payload計40B）を積み、同周期の ImuEskf と index で
/// 対応させる（WireDuty400 と同じ考え方）。0x4C を判別できないパーサは
/// [id][size] 枠組みで単純にスキップする。
struct WireFlightPhase400 {
    uint8_t flight_state;   // FlightState                  / 飛行状態
    uint8_t flip_phase;     // FlipPhase (0 = Idle)         / フリップのフェーズ
    uint8_t flip_result;    // FlipResult                   / フリップの結果
    int16_t flip_phi;       // flip angle [rad] × kFlipPhiScale / フリップ積算回転角
};
static_assert(sizeof(WireFlightPhase400) == 5, "wire drift");

/// 200Hz attitude/rate cascade trace sample (roll, pitch) — what the tilt loops ACTUALLY did,
/// for attitude-loop identification and tuning. One kPktAttitudeLoop200 ENTRY carries
/// kAttitudeLoopSamplesPerPacket (4) of these (160 B payload), taken at batch indices 1,3,5,7
/// (see kAttitudeLoopFirstIndex). All fields are int16 with the scales named per field;
/// out-of-range values saturate (quantize()). Index 0 = roll, 1 = pitch.
/// 200Hz 姿勢/レート・カスケードのトレース（ロール・ピッチ）— 傾きループが「実際に」何をしたか
/// （姿勢ループの同定・調整用）。kPktAttitudeLoop200 の 1 エントリに
/// kAttitudeLoopSamplesPerPacket（4）個分（payload 160 B）を積み、バッチ index 1,3,5,7 から
/// 採る。全項目 int16 で、スケールは項目ごとに記載。範囲外は飽和する（quantize()）。
/// 添字 0=ロール、1=ピッチ。
struct WireAttitudeLoop200 {
    int16_t att_setpoint[2];    // [rad] x kAngleRefScale  attitude PID setpoint used (after trim + test signal)
    int16_t tilt_estimate[2];   // [rad] x kAngleRefScale  estimator tilt
    int16_t att_p[2];           // [rad/s] x kTraceRateScale   attitude PID P term
    int16_t att_i[2];           // [rad/s] x kTraceRateScale   attitude PID I term
    int16_t att_d[2];           // [rad/s] x kTraceRateScale   attitude PID D term
    int16_t att_output[2];      // [rad/s] x kTraceRateScale   attitude PID output (= rate setpoint)
    int16_t rate_i[2];          // [Nm] x kTraceTorqueScale    rate PID I term
    int16_t rate_unclamped[2];  // [Nm] x kTraceTorqueScale    rate PID output before the clamp
    int16_t rate_output[2];     // [Nm] x kTraceTorqueScale    rate PID output after the clamp
    int16_t tilt_excite;        // [rad] x kAngleRefScale  tilt test-signal value this cycle
    uint16_t flags;             // trace_flag bits (data_types.hpp)
};
static_assert(sizeof(WireAttitudeLoop200) == 40, "wire drift");

/// 50Hz flags entry — pilot buttons, controller flip readiness, pre-arm block
/// reason and attitude-check verdicts. These are slow facts (a button press
/// lasts >= 20 ms), so one record per unified packet (50 Hz, the pilot-record
/// rate) is enough. Entry id 0x4D; an unknown-id parser skips it by size.
/// 50Hz フラグエントリ — 操縦ボタン、制御器のフリップ準備状態、ARM 前の阻害理由、
/// 姿勢チェックの判定。遅い事実（ボタン押下は 20 ms 以上続く）なので統合パケット
/// あたり 1 件（50Hz、pilot レコードと同じレート）で足りる。エントリ id 0x4D。
/// id を判別できないパーサは size でスキップする。
struct WireFlightFlags {
    uint32_t timestamp_us;
    uint8_t  pilot_buttons;       // kPilotButton* bits
    uint8_t  status_flags;        // kFlag* bits
    uint8_t  flip_block_reason;   // FlipBlockReason (meaningful when !flip_ready)
    uint8_t  arm_block;           // ArmBlock (0 = pre-arm gates pass)
};
static_assert(sizeof(WireFlightFlags) == 8, "wire drift");

/// 50Hz pilot input entry — FMT_CONTROL '<I 4f' (20B)
struct WireControl {
    uint32_t timestamp_us;
    float    throttle;   // 0..1
    float    roll, pitch, yaw;   // −1..1
};
static_assert(sizeof(WireControl) == 20, "wire drift");

/// 50Hz control-reference entry — FMT_CTRL_REF_V3 '<I 2B 2h 5f' (30B)
struct WireCtrlRef {
    uint32_t timestamp_us;
    uint8_t  flight_mode;      // 0=ACRO 1=STAB 2=ALT 3=POS
    uint8_t  reserved;
    int16_t  angle_ref[2];     // value × 10000 [rad] R,P
    float    total_thrust;     // [N]
    float    motor_duty[4];    // FR, RR, RL, FL
};
static_assert(sizeof(WireCtrlRef) == 30, "wire drift");

/// Low-rate sensor entries — FMT_FLOW '<I 2h B' / FMT_TOF '<I f B' /
/// FMT_BARO '<I 2f' / FMT_MAG '<I 3f'
struct WireFlow {
    uint32_t timestamp_us;
    int16_t  dx, dy;       // [counts]
    uint8_t  quality;
};
static_assert(sizeof(WireFlow) == 9, "wire drift");

struct WireTof {
    uint32_t timestamp_us;
    float    distance;     // [m]
    uint8_t  status;       // 0 = valid
};
static_assert(sizeof(WireTof) == 9, "wire drift");

struct WireBaro {
    uint32_t timestamp_us;
    float    altitude;     // [m] relative
    float    pressure;     // [hPa] (NOTE: hPa on the wire, Pa inside the firmware)
};
static_assert(sizeof(WireBaro) == 12, "wire drift");

struct WireMag {
    uint32_t timestamp_us;
    float    mag[3];       // [µT] body
};
static_assert(sizeof(WireMag) == 16, "wire drift");

/// Standalone 1Hz status packet — 60B total (header 4B + payload 55B + checksum 1B).
/// The 9 rate-PID gains let the PC-side tools reconstruct motor commands.
/// current_ma was appended AFTER pid_gains (not inserted) so udp_capture.py can
/// keep decoding older firmware images by TOTAL packet length alone: v1=17B
/// (12B payload, no gains, no current), v2=53B (48B payload, +9 gains), v3=57B
/// (52B payload, +current_ma), v4=60B (55B payload, +vehicle_id[3]) — see udp_capture.py's
/// PKT_STATUS length dispatch.
/// 単独 1Hz ステータスパケット（計 60B = header 4B + payload 55B + checksum 1B）。
/// レート PID ゲイン 9 個は PC 側ツールのモータ指令再構成用。current_ma は pid_gains
/// の後ろに追記した（挿入ではない）ので、udp_capture.py はパケット全長だけで旧ファーム
/// も読み続けられる: v1=17B（payload12B, ゲイン無し・電流無し）、v2=53B（payload48B,
/// +ゲイン9個）、v3=57B（payload52B, +current_ma）、v4=60B（payload55B,
/// +vehicle_id[3]）— udp_capture.py の PKT_STATUS 長分岐を参照。
struct WireStatusPayload {
    uint32_t uptime_ms;
    float    voltage;          // [V]
    uint8_t  flight_state;     // FlightState
    uint8_t  sensor_health;    // healthy_mask bits
    uint8_t  eskf_status;      // bit0 = estimator initialized
    uint8_t  reset_reason;     // esp_reset_reason() at boot: 1=POWERON, 3=SW, 4=PANIC,
                               // 5=INT_WDT, 6=TASK_WDT, 9=BROWNOUT (was `padding`, so
                               // the 48B wire size is unchanged). Lets a crash cause be
                               // read over WiFi (no serial); it is constant per boot.
                               // 起動時リセット理由。墜落→再起動後に無線で原因を読める。
    float    pid_gains[9];     // roll kp/ti/td, pitch kp/ti/td, yaw kp/ti/td
    float    current_ma;       // [mA] battery current (PowerData.current) — CW/CCW motor
                               // asymmetry diagnostics + in-flight current monitoring.
                               // Appended last for wire compatibility (see struct comment).
                               // バッテリ電流。CW/CCW モータ非対称診断＋飛行中電流監視用。
                               // 電文互換のため末尾に追記（struct コメント参照）。
    uint8_t  vehicle_id[3];    // Lower 3 bytes of the Wi-Fi STA MAC (big-endian, as printed:
                               // MAC aa:bb:cc:dd:ee:ff -> dd, ee, ff). Separates logs of
                               // different vehicles. v4 (60 B) and later only.
                               // Wi-Fi STA MAC の下位 3 バイト（表記順: dd, ee, ff）。機体ごとの
                               // ログを区別する。v4（60 B）以降のみ。
};
static_assert(sizeof(WireStatusPayload) == 55, "wire drift");

#pragma pack(pop)

// =============================================================================
// Packing helpers (pure functions — host-unit-testable)
// パッキングヘルパ（純粋関数 — ホスト単体テスト可能）
// =============================================================================

/// Quantize a float to int16: round to nearest, saturate. (Truncation would
/// turn 0.0123 × 10000 = 122.99… into 122 — a systematic −0.5 LSB bias.)
/// float → int16 量子化: 四捨五入＋飽和。（切り捨てだと 0.0123×10000 = 122.99…
/// が 122 になり、系統的な −0.5 LSB バイアスが乗る。）
inline int16_t quantize(float value, float scale)
{
    const float scaled = value * scale;
    if (scaled >=  32767.0f) return  32767;
    if (scaled <= -32767.0f) return -32767;
    return static_cast<int16_t>(scaled >= 0.0f ? scaled + 0.5f : scaled - 0.5f);
}

/// Quantize a 0..1 duty to uint16: round to nearest, clamp to [0, kDutyScale].
/// A separate function from quantize() (signed, symmetric saturation for
/// biases/rates) because duty is never negative — a shared signed helper
/// would carry a low-clamp branch this caller can never hit.
/// duty(0..1) を uint16 へ量子化: 四捨五入、[0, kDutyScale] にクランプ。
/// duty は負にならないため quantize()（バイアス/レート用の符号付き対称
/// 飽和）とは別関数にした — 共用すると絶対に作動しない下側クランプ分岐を
/// 抱えることになる。
inline uint16_t quantizeDuty(float duty)
{
    const float scaled = duty * kDutyScale;
    if (scaled <= 0.0f) return 0;
    if (scaled >= kDutyScale) return static_cast<uint16_t>(kDutyScale);
    return static_cast<uint16_t>(scaled + 0.5f);
}

/// Quantize a flip rotation angle [rad] to int16 (× kFlipPhiScale, saturating).
/// フリップ積算回転角 [rad] を int16 へ量子化（× kFlipPhiScale、飽和）。
inline int16_t quantizeFlipPhi(float phi_rad)
{
    return quantize(phi_rad, kFlipPhiScale);
}

/// Pack one AttitudeLoopTrace into the 40 B wire sample (roll/pitch quantized to int16).
/// AttitudeLoopTrace を 40 B の電文サンプルへ詰める（ロール/ピッチを int16 に量子化）。
inline WireAttitudeLoop200 packAttitudeLoop(const AttitudeLoopTrace& trace)
{
    WireAttitudeLoop200 wire = {};
    for (int axis = 0; axis < 2; ++axis) {
        wire.att_setpoint[axis]   = quantize(trace.att_setpoint[axis], kAngleRefScale);
        wire.tilt_estimate[axis]  = quantize(trace.tilt_estimate[axis], kAngleRefScale);
        wire.att_p[axis]          = quantize(trace.att_p[axis], kTraceRateScale);
        wire.att_i[axis]          = quantize(trace.att_i[axis], kTraceRateScale);
        wire.att_d[axis]          = quantize(trace.att_d[axis], kTraceRateScale);
        wire.att_output[axis]     = quantize(trace.att_output[axis], kTraceRateScale);
        wire.rate_i[axis]         = quantize(trace.rate_i[axis], kTraceTorqueScale);
        wire.rate_unclamped[axis] = quantize(trace.rate_unclamped[axis], kTraceTorqueScale);
        wire.rate_output[axis]    = quantize(trace.rate_output[axis], kTraceTorqueScale);
    }
    wire.tilt_excite = quantize(trace.tilt_excite, kAngleRefScale);
    wire.flags       = trace.flags;
    return wire;
}

/// XOR checksum over a byte range — matches udp_capture.py's verifier.
/// バイト列の XOR チェックサム — udp_capture.py の検証と一致。
inline uint8_t xorChecksum(const uint8_t* data, size_t length)
{
    uint8_t sum = 0;
    for (size_t i = 0; i < length; ++i) {
        sum ^= data[i];
    }
    return sum;
}

/// Incremental builder for the unified packet 0x50. Usage:
///   begin(seq, samples) → addEntry()... → finish() → send buffer()/length().
/// 統合パケット 0x50 のビルダ。begin → addEntry... → finish の順に使う。
class UnifiedPacketBuilder {
public:
    /// Write the header and the three fixed 8-sample blocks.
    /// ヘッダと固定 3 ブロック（8 サンプル分）を書き込む。
    void begin(uint16_t sequence, const LogStreamSample samples[kSamplesPerPacket])
    {
        WireHeader header = {};
        header.packet_id    = kPktUnified;
        header.sequence     = sequence;
        header.sample_count = kSamplesPerPacket;
        length_ = 0;
        append(&header, sizeof(header));

        for (int i = 0; i < kSamplesPerPacket; ++i) {
            WireImuEskf imu = {};
            imu.timestamp_us = samples[i].timestamp;
            for (int axis = 0; axis < 3; ++axis) {
                imu.gyro[axis]       = samples[i].gyro[axis];
                imu.accel[axis]      = samples[i].accel[axis];
                imu.gyro_raw[axis]   = samples[i].gyro[axis];
                imu.accel_raw[axis]  = samples[i].accel[axis];
                imu.gyro_bias[axis]  = quantize(samples[i].gyro_bias[axis], kBiasScale);
                imu.accel_bias[axis] = quantize(samples[i].accel_bias[axis], kBiasScale);
            }
            for (int k = 0; k < 4; ++k) {
                imu.quat[k] = samples[i].quat[k];
            }
            append(&imu, sizeof(imu));
        }
        for (int i = 0; i < kSamplesPerPacket; ++i) {
            WirePosVel pv = {};
            pv.timestamp_us = samples[i].timestamp;
            for (int axis = 0; axis < 3; ++axis) {
                pv.pos[axis] = samples[i].pos[axis];
                pv.vel[axis] = samples[i].vel[axis];
            }
            append(&pv, sizeof(pv));
        }
        for (int i = 0; i < kSamplesPerPacket; ++i) {
            WireRateRef rr = {};
            for (int axis = 0; axis < 3; ++axis) {
                rr.rate_ref[axis] = quantize(samples[i].rate_ref[axis], kRateRefScale);
            }
            append(&rr, sizeof(rr));
        }

        // entry_count placeholder — patched by addEntry()
        // entry_count の場所取り — addEntry() が更新する
        entry_count_offset_ = length_;
        const uint8_t zero = 0;
        append(&zero, 1);
    }

    /// Append one [id][size][payload] sensor entry. False if it would not fit.
    /// [id][size][payload] エントリを 1 つ追加。収まらなければ false。
    bool addEntry(uint8_t sensor_id, const void* payload, uint8_t size)
    {
        if (length_ + 2 + size + 1 > kUnifiedMaxSize) {   // +1 = checksum reserve
            return false;
        }
        buffer_[length_++] = sensor_id;
        buffer_[length_++] = size;
        std::memcpy(&buffer_[length_], payload, size);
        length_ += size;
        ++buffer_[entry_count_offset_];
        return true;
    }

    /// Append the XOR checksum; returns the final datagram length.
    /// XOR チェックサムを付け、最終データグラム長を返す。
    size_t finish()
    {
        buffer_[length_] = xorChecksum(buffer_, length_);
        ++length_;
        return length_;
    }

    const uint8_t* buffer() const { return buffer_; }
    size_t length() const { return length_; }

private:
    void append(const void* data, size_t size)
    {
        std::memcpy(&buffer_[length_], data, size);
        length_ += size;
    }

    uint8_t buffer_[kUnifiedMaxSize] = {};
    size_t  length_ = 0;
    size_t  entry_count_offset_ = 0;
};

/// Build the standalone 1Hz status packet into `buffer` (≥ 60B); returns length.
/// 単独 1Hz ステータスパケットを buffer（60B 以上）へ構築し、長さを返す。
inline size_t buildStatusPacket(uint8_t* buffer, uint16_t sequence,
                                const WireStatusPayload& payload)
{
    WireHeader header = {};
    header.packet_id    = kPktStatus;
    header.sequence     = sequence;
    header.sample_count = 1;
    std::memcpy(buffer, &header, sizeof(header));
    std::memcpy(buffer + sizeof(header), &payload, sizeof(payload));
    const size_t body = sizeof(header) + sizeof(payload);
    buffer[body] = xorChecksum(buffer, body);
    return body + 1;
}

}  // namespace datastream
}  // namespace sf
