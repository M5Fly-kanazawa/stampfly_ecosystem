/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file data_stream.cpp
 * @brief Data Stream server implementation (see data_stream.hpp).
 *        Data Stream サーバ実装（data_stream.hpp 参照）。
 *
 * Loss-prevention design carried over from the proven firmware/vehicle:
 *   1. exclusive log mode — the 50Hz monitoring telemetry is suppressed while
 *      a capture is active (TelemetryTask checks isActive())
 *   2. reset-on-start — the ring backlog is discarded when a client connects,
 *      so a capture never begins with stale half-batches
 *   3. non-blocking fire-and-forget sendto — a slow/absent receiver cannot
 *      stall the 50Hz loop; failures are counted, not retried
 *   4. ring catch-up — the drain loop empties however many samples are
 *      pending, so a late cycle sends 2 packets instead of losing data
 *   5. heartbeat watchdog — 5 s of client silence stops the stream and frees
 *      the WiFi bandwidth
 * 実証済み firmware/vehicle から引き継いだ欠損防止設計:
 *   1. 排他ログモード — キャプチャ中は 50Hz モニタ用テレメトリを抑止
 *      （TelemetryTask が isActive() を参照する）
 *   2. 接続時リセット — クライアント接続時にリングの滞留を破棄し、
 *      古い半端バッチからキャプチャが始まらないようにする
 *   3. ノンブロッキング fire-and-forget sendto — 受信者が遅い/居なくても
 *      50Hz ループは止まらない。失敗は計数のみで再送しない
 *   4. リング追いつき — 排出ループは滞留分を全て掃くので、遅れた周期は
 *      データを失わず 2 パケット送る
 *   5. ハートビート監視 — クライアント 5 秒無音で配信を止め WiFi 帯域を解放
 *
 * @design requirements.md §7 — Data Stream（解析用・全レート・UDP）       [OK]
 * @design architecture.md §5 — ログフロー: Data Stream                    [OK]
 */

#include "data_stream.hpp"

#include <cstring>
// NOTE: do NOT also #include <fcntl.h> here. fcntl()/F_GETFL/F_SETFL/
// O_NONBLOCK below are already supplied transitively via data_stream.hpp ->
// lwip/sockets.h (its inert socket shim declares its own fixed-arity
// fcntl()). On the SILS host bench, adding the real <fcntl.h> in the same
// translation unit re-declares fcntl() with libc's variadic signature
// (int, int, ...) and fails to compile on Linux/macOS ("conflicting
// declaration") — telemetry.cpp / api_task.cpp already rely on the
// sockets.h-provided fcntl() alone for the identical non-blocking-socket
// pattern; follow that precedent here instead of including <fcntl.h>.
// 注意: ここで <fcntl.h> を追加 include しないこと。下で使う fcntl()/F_GETFL/
// F_SETFL/O_NONBLOCK は data_stream.hpp -> lwip/sockets.h 経由で既に供給済み
// （inert ソケットシムが固定引数の fcntl() を自前宣言する）。SILS ホストベンチで
// 同一翻訳単位に本物の <fcntl.h> を追加すると、libc の可変引数シグネチャ
// (int, int, ...) で fcntl() が再宣言され、Linux/macOS では
//「conflicting declaration」でコンパイルに失敗する — telemetry.cpp /
// api_task.cpp も同じ非ブロッキングソケットパターンを sockets.h 提供の
// fcntl() だけで賄っている。ここでもその前例に倣う。

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_system.h"   // esp_reset_reason() — boot crash cause for telemetry

#include "topics.hpp"
#include "params.hpp"
#include "failsafe_status_guard.hpp"   // isFailsafeStatusStaleForDisplay()
#include "log_sink.hpp"   // text-log output path of the log sink / ログシンクのテキストログ側の出力経路

static const char* TAG = "DataStream";

namespace sf {

// -----------------------------------------------------------------------------
// init — bind UDP 8890 (non-blocking) and wait for client commands.
// init — UDP 8890 を bind（ノンブロッキング）しクライアントコマンドを待つ。
// -----------------------------------------------------------------------------
void DataStream::init()
{
    socket_fd_ = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (socket_fd_ < 0) {
        ESP_LOGE(TAG, "socket() failed: errno=%d", errno);
        return;
    }

    sockaddr_in addr = {};
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port        = htons(datastream::kUdpLogPort);
    if (::bind(socket_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        ESP_LOGE(TAG, "bind(%u) failed: errno=%d",
                 static_cast<unsigned>(datastream::kUdpLogPort), errno);
        ::close(socket_fd_);
        socket_fd_ = -1;
        return;
    }

    // Non-blocking: both the command recvfrom (polled at 50Hz) and the stream
    // sendto (fire-and-forget) must never stall the telemetry loop.
    // ノンブロッキング: コマンド recvfrom（50Hz ポーリング）も配信 sendto
    // （fire-and-forget）もテレメトリループを止めてはならない。
    int flags = ::fcntl(socket_fd_, F_GETFL, 0);
    if (flags >= 0) {
        ::fcntl(socket_fd_, F_SETFL, flags | O_NONBLOCK);
    }

    ESP_LOGI(TAG, "Data Stream ready on UDP %u (start=0x%02X stop=0x%02X)",
             static_cast<unsigned>(datastream::kUdpLogPort),
             datastream::kCmdStartLog, datastream::kCmdStopLog);
}

// -----------------------------------------------------------------------------
// update — one 50Hz cycle.
// update — 50Hz の 1 周期。
// -----------------------------------------------------------------------------
void DataStream::update()
{
    if (socket_fd_ < 0) {
        return;
    }

    handleCommands();

    if (!active_) {
        return;   // ring keeps drop-oldest on its own / リングは自前で最古上書き
    }

    // Heartbeat watchdog (5 s of client silence → stop).
    // ハートビート監視（クライアント 5 秒無音 → 停止）。
    const int64_t now_us = esp_timer_get_time();
    if (now_us - last_heartbeat_us_ >
        static_cast<int64_t>(datastream::kHeartbeatTimeoutMs) * 1000) {
        stopStream("heartbeat timeout");
        return;
    }

    // Drain the ring: nominal 8 samples per 50Hz cycle; a delayed cycle has
    // more samples and emits several packets (catch-up, loss-prevention #4).
    // リング排出: 公称は 50Hz 周期あたり 8 件。遅れた周期ではリングに多めに溜まっていて複数
    // パケットを送る（追いつき、欠損防止④）。
    LogStreamSample sample;
    while (log_stream.read(sample)) {
        batch_[batch_count_++] = sample;
        if (batch_count_ == datastream::kSamplesPerPacket) {
            emitUnified();
            batch_count_ = 0;
        }
    }

    // ESP_LOG text lines from the log sink: at most every kTextLogSendPeriodCycles-th cycle, bounded bytes per
    // packet (non-blocking sendto).
    // ログシンクの ESP_LOG の行。kTextLogSendPeriodCycles 周期に 1 回まで、1 パケットのバイト数に上限（ノンブロッキングの sendto）。
    emitTextLog();

    // 1Hz status (uptime, battery, rate-PID gains, ToF / loop-timing / non-finite / loss diagnostics).
    // 1Hz ステータス（稼働時間・電池・レート PID ゲイン・ToF・ループ周期・有限でない数・欠落の診断値）。
    if ((++update_count_ % 50) == 0) {
        sendStatus();
    }
}

// -----------------------------------------------------------------------------
// handleCommands — drain all pending 1-byte client commands.
// handleCommands — 滞留しているクライアントコマンド（1 バイト）を全て処理。
// -----------------------------------------------------------------------------
void DataStream::handleCommands()
{
    uint8_t command = 0;
    sockaddr_in src = {};
    socklen_t src_len = sizeof(src);

    while (true) {
        const ssize_t received =
            ::recvfrom(socket_fd_, &command, 1, 0,
                       reinterpret_cast<sockaddr*>(&src), &src_len);
        if (received < 1) {
            return;   // no more commands (non-blocking) / コマンドなし
        }

        switch (command) {
        case datastream::kCmdStartLog:
            startStream(src);
            break;
        case datastream::kCmdStopLog:
            stopStream("client stop");
            break;
        case datastream::kCmdHeartbeat:
            last_heartbeat_us_ = esp_timer_get_time();
            break;
        default:
            break;   // unknown command — ignore / 不明コマンドは無視
        }
        src_len = sizeof(src);
    }
}

// -----------------------------------------------------------------------------
// startStream — register the sender as the client; reset the stream state.
// startStream — 送信元をクライアントとして登録し、配信状態をリセットする。
// -----------------------------------------------------------------------------
void DataStream::startStream(const sockaddr_in& client)
{
    client_            = client;
    active_            = true;
    last_heartbeat_us_ = esp_timer_get_time();
    batch_count_       = 0;
    send_drops_        = 0;
    entry_drops_       = 0;
    text_seq_          = 0;
    text_cycle_        = 0;

    // Reset-on-start (loss-prevention #2): discard the ring backlog so the
    // capture starts at "now", not with however many stale samples piled up.
    // 接続時リセット（欠損防止②）: リングの滞留を破棄し、キャプチャが古い
    // 滞留サンプルからでなく「今」から始まるようにする。
    LogStreamSample discard;
    while (log_stream.read(discard)) {
    }
    FlowData flow_discard;
    while (log_flow.read(flow_discard)) {
    }
    // The ring counts overflow even while nobody drains it (no capture): report only what is lost from here.
    // リングは誰も排出しない間（取得なし）も溢れを数える: ここから先の欠落だけを報告する。
    log_stream_overflow_base_ = log_stream.overflowCount();

    // The WiFi output path of the log sink starts empty, BEFORE the next line is logged, so the capture's
    // first text line is the one below.
    // ログシンクの WiFi 側の出力経路は空から始める。次の行を出す「前」に行うので、取得の最初のテキスト行は下の行になる。
    log_sink::setWifiCapture(true);

    ESP_LOGI(TAG, "Capture START → client registered (50 pkt/s, ~48 KB/s)");
}

void DataStream::stopStream(const char* reason)
{
    if (!active_) {
        return;
    }
    active_ = false;
    ESP_LOGI(TAG, "Capture STOP (%s) — %lu sendto drops, %lu entry drops",
             reason, static_cast<unsigned long>(send_drops_),
             static_cast<unsigned long>(entry_drops_));
    log_sink::setWifiCapture(false);   // after the line above, which the capture no longer carries / 上の行の後（その行は取得にはもう載らない）
}

// -----------------------------------------------------------------------------
// emitUnified — build one 0x50 packet from the 8-sample batch + entries, send.
// emitUnified — 8 サンプルバッチ＋エントリから 0x50 を 1 つ組んで送信する。
// -----------------------------------------------------------------------------
void DataStream::emitUnified()
{
    datastream::UnifiedPacketBuilder builder;
    builder.begin(unified_seq_++, batch_);
    appendEntries(builder);
    const size_t length = builder.finish();
    sendDatagram(builder.buffer(), length);
}

// -----------------------------------------------------------------------------
// countDrop — make entry overflow produce a warning. addEntry() rejects an entry when the
// packet would exceed kUnifiedMaxSize; losing it without a warning cost us the mag
// channel once already (found only by a hardware capture). Every rejection is
// counted and warned about, so adding future entries (front ToF, ESKF P-diag)
// can never shrink the log again without a warning ("no unannounced caps").
// countDrop — エントリ溢れを警告として出力する。addEntry() はパケットが
// kUnifiedMaxSize を超えるとエントリを拒否する。警告なく失うと mag チャネルを
// 丸ごと失った実績がある（実機キャプチャで偶然発見）。拒否は全て計数・警告し、
// 将来のエントリ追加（前方 ToF・ESKF P対角）で二度と警告なくログの項目が減らないようにする
// （silent caps 禁止）。
// -----------------------------------------------------------------------------
void DataStream::countDrop(bool added)
{
    if (added) {
        return;
    }
    if ((++entry_drops_ % 50) == 1) {   // ~once per second at 50Hz when dropping
        ESP_LOGW(TAG, "unified packet FULL — entry dropped (x%lu): raise "
                      "kUnifiedMaxSize (%u B)",
                 static_cast<unsigned long>(entry_drops_),
                 static_cast<unsigned>(datastream::kUnifiedMaxSize));
    }
}

// -----------------------------------------------------------------------------
// append400HzEntries — 400Hz entries of the batch that system identification needs (duty, pre-mixer output).
// append400HzEntries — バッチの 400Hz エントリのうち、同定に要るもの（duty、ミキサー手前の出力）。
// -----------------------------------------------------------------------------
void DataStream::append400HzEntries(datastream::UnifiedPacketBuilder& builder)
{
    // 400Hz motor duty — the actual PLANT INPUT the mixer sent this control
    // cycle (all 8 samples of the batch, paired by index with the
    // ImuEskf/RateRef blocks begin() already wrote). Added FIRST so it is
    // the last entry ever rejected by addEntry()'s size cap: rate-loop
    // system identification (`sf sysid fit`) needs the real duty, not a
    // Kp-reconstructed guess, and losing it without a warning would degrade
    // every future fit without anyone noticing (see countDrop()).
    // 400Hz モータduty — この制御周期でミキサが実際に送った「プラント入力」
    // （バッチ8サンプル全て、begin() が既に書いた ImuEskf/RateRef ブロックと
    // 同じ index で対応）。addEntry() のサイズ上限で最後まで拒否されないよう
    // 先頭に追加する — レートループ同定（`sf sysid fit`）には Kp から推測した
    // 値でなく実際の duty が要る。警告なく失うと検出されないまま将来の同定
    // 精度が徐々に低下する（countDrop() 参照）。
    datastream::WireDuty400 duty400[datastream::kSamplesPerPacket] = {};
    for (int i = 0; i < datastream::kSamplesPerPacket; ++i) {
        for (int m = 0; m < 4; ++m) {
            duty400[i].duty[m] = datastream::quantizeDuty(batch_[i].duty[m]);
        }
    }
    countDrop(builder.addEntry(datastream::kPktDuty400, duty400, sizeof(duty400)));

    // 400Hz control_output — the PRE-MIXER commanded thrust+torque (all 8
    // samples of the batch, same index pairing as duty400 above). Lets
    // `sf sysid fit`/`rate-fit` identify the plant regardless of which
    // mixer flew, and gives a mixer-gain diagnostic when compared against
    // duty400. Added right after duty400 for the same reason duty400 is
    // added first (see countDrop() below): both are required for
    // system identification and should be the last entries ever dropped.
    // 400Hz control_output — ミキサー手前の指令推力＋トルク（バッチ8サンプル
    // 全て、上の duty400 と同じ index 対応）。`sf sysid fit`/`rate-fit` が
    // どのミキサーで飛んだかを判別せずに同定できるようになり、duty400 と突き
    // 合わせればミキサーゲインの診断も得られる。duty400 の直後に追加する
    // 理由も同じ（下の countDrop() 参照） — どちらも同定にとって欠かせず、
    // 最後まで落とされないようにする。
    datastream::WireControlOutput400 ctrl_output400[datastream::kSamplesPerPacket] = {};
    for (int i = 0; i < datastream::kSamplesPerPacket; ++i) {
        ctrl_output400[i].thrust = batch_[i].thrust;
        for (int a = 0; a < 3; ++a) {
            ctrl_output400[i].torque[a] = batch_[i].torque[a];
        }
    }
    countDrop(builder.addEntry(datastream::kPktCtrlOutput400, ctrl_output400,
                               sizeof(ctrl_output400)));
}

// -----------------------------------------------------------------------------
// appendFlightPhase400Entry — 400Hz flight state + flip phase entry.
// appendFlightPhase400Entry — 400Hz の飛行状態＋フリップのフェーズのエントリ。
// -----------------------------------------------------------------------------
void DataStream::appendFlightPhase400Entry(datastream::UnifiedPacketBuilder& builder)
{
    // 400Hz flight state + flip phase/result/angle (8 samples, index-paired like
    // duty400). Placed after the system-identification entries so a full packet
    // drops it before them (see countDrop()).
    // 400Hz 飛行状態＋フリップのフェーズ/結果/角度（8サンプル、duty400 と同じ index
    // 対応）。同定用エントリの後に置き、パケット満杯時はそちらより先に落ちるようにする
    // （countDrop() 参照）。
    datastream::WireFlightPhase400 phase400[datastream::kSamplesPerPacket] = {};
    for (int i = 0; i < datastream::kSamplesPerPacket; ++i) {
        phase400[i].flight_state = batch_[i].flight_state;
        phase400[i].flip_phase   = batch_[i].flip_phase;
        phase400[i].flip_result  = batch_[i].flip_result;
        phase400[i].flip_phi     = datastream::quantizeFlipPhi(batch_[i].flip_phi_rad);
    }
    countDrop(builder.addEntry(datastream::kPktFlightPhase400, phase400,
                               sizeof(phase400)));
}

// -----------------------------------------------------------------------------
// appendFlightFlagsEntry — 50Hz flags entry.
// appendFlightFlagsEntry — 50Hz のフラグエントリ。
// -----------------------------------------------------------------------------
void DataStream::appendFlightFlagsEntry(datastream::UnifiedPacketBuilder& builder)
{
    // 50Hz flags: pilot buttons, flip readiness, pre-arm block reason, attitude verdicts.
    // The controller-derived facts (flip_ready/flip_block_reason) keep the last value
    // ControlTask published: controller_status is not republished while disarmed, so read
    // them together with flight_state (flight_phase stream).
    // 50Hz フラグ: 操縦ボタン、フリップ準備、ARM 阻害理由、姿勢判定。制御器由来の事実
    // （flip_ready/flip_block_reason）は ControlTask が最後に発行した値のまま:
    // disarm 中は controller_status が再発行されないため、flight_state
    // （flight_phase ストリーム）と合わせて読むこと。
    const SystemMode       flag_mode   = system_mode.latest();
    const SystemStatus     flag_status = system_status.latest();
    const PilotRequest     flag_pilot  = pilot_request.latest();
    const ControllerStatus flag_ctrl   = controller_status.latest();
    datastream::WireFlightFlags flags = {};
    flags.timestamp_us = batch_[datastream::kSamplesPerPacket - 1].timestamp;   // IMU clock / IMU 時計
    flags.pilot_buttons = (flag_pilot.arm ? datastream::kPilotButtonArm : 0) |
                          (flag_pilot.flip_button ? datastream::kPilotButtonFlip : 0);
    flags.status_flags  = (flag_ctrl.flip_ready ? datastream::kFlagFlipReady : 0) |
                          (flag_status.attitude_mismatch ? datastream::kFlagAttitudeMismatch : 0) |
                          (flag_status.attitude_verified ? datastream::kFlagAttitudeVerified : 0);
    flags.flip_block_reason = flag_ctrl.flip_block_reason;
    flags.arm_block         = flag_mode.arm_block;
    countDrop(builder.addEntry(datastream::kPktFlightFlags, &flags, sizeof(flags)));
}

// -----------------------------------------------------------------------------
// appendCtrlRefEntry — 50Hz control references, motor duty and the thrust-excitation state.
// appendCtrlRefEntry — 50Hz の制御目標・モータ duty・推力励振の状態。
// -----------------------------------------------------------------------------
void DataStream::appendCtrlRefEntry(datastream::UnifiedPacketBuilder& builder, const LogStreamSample& last)
{
    // The angle references and the duty come from the batch's LAST sample. The altitude and horizontal targets and the thrust-excitation
    // state are the controller's own, read from controller_status (R5: by topic). controller_status is not republished while disarmed,
    // so the targets and the excitation state are written as 0 then (the values would be those of the last armed cycle).
    // 姿勢の目標と duty はバッチの最終サンプルから。高さと水平の目標と推力励振の状態は制御器のもので、controller_status から読む（R5: トピック経由）。
    // controller_status は disarm 中は再発行されないので、そのときは 0 を書く（値は最後の ARM 中の周期のものになる）。
    const bool armed = system_mode.latest().armed;
    const ControllerStatus status = controller_status.latest();
    datastream::WireCtrlRef ctrl_ref = {};
    ctrl_ref.timestamp_us = last.timestamp;
    ctrl_ref.flight_mode  = last.flight_mode;
    ctrl_ref.angle_ref[0] = datastream::quantize(last.angle_ref[0], datastream::kAngleRefScale);
    ctrl_ref.angle_ref[1] = datastream::quantize(last.angle_ref[1], datastream::kAngleRefScale);
    ctrl_ref.total_thrust = last.thrust;
    for (int i = 0; i < 4; ++i) {
        ctrl_ref.motor_duty[i] = last.duty[i];   // FR, RR, RL, FL
    }
    if (armed) {
        ctrl_ref.alt_setpoint    = status.reference_altitude_m;
        ctrl_ref.alt_vel_target  = status.reference_climb_velocity_mps;
        ctrl_ref.climb_rate_cmd  = status.reference_climb_rate_command_mps;
        ctrl_ref.pos_setpoint_x  = status.reference_position_ned[0];
        ctrl_ref.pos_setpoint_y  = status.reference_position_ned[1];
        ctrl_ref.thrust_excitation = static_cast<uint8_t>(
            (status.thrust_excitation_state & datastream::kThrustExcitationStateMask) |
            (status.thrust_excitation_waveform << datastream::kThrustExcitationWaveformShift));
        ctrl_ref.thrust_excitation_amplitude = static_cast<uint8_t>(status.thrust_excitation_amplitude_permille);
    }
    countDrop(builder.addEntry(datastream::kPktCtrlRef, &ctrl_ref, sizeof(ctrl_ref)));
}

// -----------------------------------------------------------------------------
// appendPilotAndReferenceEntries — pilot input, control references and the flow samples.
// appendPilotAndReferenceEntries — パイロット入力、制御目標、フローのサンプル。
// -----------------------------------------------------------------------------
void DataStream::appendPilotAndReferenceEntries(datastream::UnifiedPacketBuilder& builder)
{
    // Pilot input (50Hz cadence — one per packet, like another flight-proven firmware).
    // パイロット入力（50Hz — 飛行実績のある別ファームと同じくパケットあたり 1 件）。
    const CommandSetpoint setpoint = command_setpoint.latest();
    datastream::WireControl control = {};
    control.timestamp_us = setpoint.timestamp;
    control.throttle     = setpoint.throttle;
    control.roll         = setpoint.roll;
    control.pitch        = setpoint.pitch;
    control.yaw          = setpoint.yaw;
    countDrop(builder.addEntry(datastream::kPktControl, &control, sizeof(control)));

    appendCtrlRefEntry(builder, batch_[datastream::kSamplesPerPacket - 1]);

    // Flow: move up to kMaxFlowEntriesPerPacket samples from the log_flow ring (2 per packet at 100Hz
    // when on time), oldest first; the rest wait in the ring for the next packet. Flow dx/dy are
    // INCREMENTAL — displacement since the previous read — so a latest()-snapshot peek would, without a warning,
    // drop half the displacement and corrupt any offline integration/replay; every sample is sent, only
    // later if the packet is crowded. The cap keeps the last entries (barometer, magnetometer) of a
    // packet from being pushed out when a late task reads many samples (data_stream_wire.hpp).
    // Absolute sensors (ToF/baro/mag) below can use the snapshot safely.
    // フロー: log_flow リングから最大 kMaxFlowEntriesPerPacket 件（遅れなければ 100Hz で 1 パケット 2 件）を
    // 古い順に移す。残りは次のパケットのためにリングで待つ。フローの dx/dy は「差分量」— 前回読み出しからの
    // 変位 — なので、latest() スナップショット方式では変位の半分が警告なく失われ、オフラインの積分・再生が
    // 壊れる。全標本を送る（パケットが混んだときは遅れて送る）。上限は、遅れたタスクが多数の標本を読み出したときに
    // パケット末尾のエントリ（気圧・磁気）が押し出されるのを防ぐ（data_stream_wire.hpp）。
    // 下の絶対量センサ（ToF/気圧/磁気）はスナップショットで安全。
    const datastream::FlowAppendResult flow_result = datastream::appendFlowEntries(builder, log_flow);
    for (size_t rejected = 0; rejected < flow_result.rejected; ++rejected) {
        countDrop(false);
    }
}

// -----------------------------------------------------------------------------
// appendEntries — 50Hz control entries + low-rate sensor entries (on change).
// appendEntries — 50Hz の制御エントリ＋低レートセンサエントリ（更新時のみ）。
// The order is the order in the packet: the entries that identification needs come first, so a full packet drops the last ones (countDrop()).
// 順序はパケット内の順序: 同定に要るエントリを先に置き、パケットが満杯のときは後ろから落ちる（countDrop()）。
// -----------------------------------------------------------------------------
void DataStream::appendEntries(datastream::UnifiedPacketBuilder& builder)
{
    append400HzEntries(builder);
    appendFlightPhase400Entry(builder);
    appendFlightFlagsEntry(builder);
    appendToFSilenceEntry(builder);
    appendPilotAndReferenceEntries(builder);
    appendAbsoluteSensorEntries(builder);
}

// -----------------------------------------------------------------------------
// appendAbsoluteSensorEntries — low-rate ABSOLUTE sensors (bottom/front ToF, barometer, magnetometer), on change.
// appendAbsoluteSensorEntries — 低レートの「絶対量」センサ（底面・前方 ToF、気圧計、磁気センサ）。更新時のみ。
// -----------------------------------------------------------------------------
void DataStream::appendAbsoluteSensorEntries(datastream::UnifiedPacketBuilder& builder)
{
    // Low-rate ABSOLUTE sensors: append only when the per-sensor stamp advanced.
    // 低レートの「絶対量」センサ: センサ別時刻が進んだときだけ追加する。
    const SensorSnapshot snap = sensor_snapshot.latest();
    if (snap.tof_timestamp != last_tof_ts_) {
        last_tof_ts_ = snap.tof_timestamp;
        datastream::WireTof tof = {};
        tof.timestamp_us = snap.tof_timestamp;
        tof.distance     = snap.tof_distance;
        tof.status       = snap.tof_status;
        countDrop(builder.addEntry(datastream::kPktTofBottom, &tof, sizeof(tof)));
    }
    // Front ToF (0x47): same wire layout as the bottom entry. Absent sensor keeps
    // timestamp 0 == last_tof_front_ts_, so no entry is emitted.
    // 前方 ToF (0x47): 底面と同じ電文構造。センサ無しなら timestamp 0 のままで
    // last_tof_front_ts_ と等しく、エントリは出ない。
    if (snap.tof_front_timestamp != last_tof_front_ts_) {
        last_tof_front_ts_ = snap.tof_front_timestamp;
        datastream::WireTof tof_front = {};
        tof_front.timestamp_us = snap.tof_front_timestamp;
        tof_front.distance     = snap.tof_front_distance;
        tof_front.status       = snap.tof_front_status;
        countDrop(builder.addEntry(datastream::kPktTofFront, &tof_front, sizeof(tof_front)));
    }
    if (snap.baro_timestamp != last_baro_ts_) {
        last_baro_ts_ = snap.baro_timestamp;
        datastream::WireBaro baro = {};
        baro.timestamp_us = snap.baro_timestamp;
        baro.altitude     = snap.baro_altitude;
        baro.pressure     = snap.baro_pressure * 0.01f;   // Pa → hPa (wire unit)
        countDrop(builder.addEntry(datastream::kPktBaro, &baro, sizeof(baro)));
        appendBaroHeightEntry(builder, snap);   // 0x52, next to the raw baro entry / 生の気圧エントリの隣
    }
    if (snap.mag_timestamp != last_mag_ts_) {
        last_mag_ts_ = snap.mag_timestamp;
        datastream::WireMag mag = {};
        mag.timestamp_us = snap.mag_timestamp;
        for (int i = 0; i < 3; ++i) {
            mag.mag[i] = snap.mag[i];
        }
        countDrop(builder.addEntry(datastream::kPktMag, &mag, sizeof(mag)));
    }
#if CONFIG_SF_ENABLE_UWB
    // UWB (0x53): UwbTask's own measurement, one entry per ranging cycle. Last, so it never takes the room of another
    // entry; when it does not fit it is not lost, the next packet tries again (hence no countDrop).
    // UWB（0x53）: UwbTask の測定。測距 1 周ごとに 1 エントリ。最後に積むので、他のエントリの場所を奪わない。
    // 収まらないときも失われず、次のパケットで再び試す（だから countDrop は使わない）。
    const UwbMeasurement uwb = uwb_measurement.latest();
    if (uwb.timestamp != last_uwb_ts_) {
        const datastream::WireUwb entry = datastream::makeWireUwb(uwb);
        if (builder.addEntry(datastream::kPktUwb, &entry, sizeof(entry))) {
            last_uwb_ts_ = uwb.timestamp;
        }
    }
#endif
}

// -----------------------------------------------------------------------------
// appendBaroHeightEntry — barometric height above the floor (0x52), written with the baro entry (0x45).
// appendBaroHeightEntry — 床からの気圧高度（0x52）。baro エントリ（0x45）と同じ条件で書く。
//
// A mirror of the SensorSnapshot fields ImuTask copies from sf::BarometricHeightEstimator (observation only).
// ImuTask が sf::BarometricHeightEstimator から写す SensorSnapshot の値をそのまま運ぶ（観測のみ）。
//
// @design requirements.md §7 — Data Stream; protocol/spec/flight_log.yaml stream baro_height [OK]
// -----------------------------------------------------------------------------
void DataStream::appendBaroHeightEntry(datastream::UnifiedPacketBuilder& builder, const SensorSnapshot& snap)
{
    datastream::WireBaroHeight entry = {};
    entry.timestamp_us     = snap.baro_timestamp;
    entry.height_m         = snap.baro_height;
    entry.offset_m         = snap.baro_offset;
    entry.offset_age_decis = snap.baro_offset_age_decis;
    entry.flags            = snap.baro_height_flags;
    countDrop(builder.addEntry(datastream::kPktBaroHeight, &entry, sizeof(entry)));
}

// -----------------------------------------------------------------------------
// appendToFSilenceEntry — 50Hz downward-ToF silence facts (0x4E).
// appendToFSilenceEntry — 50Hz 下向き ToF 出力停止の事実（0x4E）。
//
// The failsafe verdict is logged as Failsafe published it; "status_stale" says that the
// publication itself stopped (a reader would then treat the ToF as silent, FailsafeStatusGuard).
// The controller fields keep the last value ControlTask published (not republished while disarmed).
// フェイルセーフの判定は Failsafe が発行したまま記録する。status_stale は発行そのものが止まったこと
// （読む側はそのとき ToF を出力停止と扱う。FailsafeStatusGuard）。制御器由来の値は ControlTask が最後に
// 発行した値のまま（disarm 中は再発行されない）。
//
// @design requirements.md §7 — Data Stream; protocol/spec/flight_log.yaml stream tof_silence [OK]
// -----------------------------------------------------------------------------
void DataStream::appendToFSilenceEntry(datastream::UnifiedPacketBuilder& builder)
{
    const FailsafeStatus   failsafe = failsafe_status.latest();
    const ToFHealth        health   = tof_health.latest();
    const ControllerStatus control  = controller_status.latest();
    const SystemMode       mode     = system_mode.latest();
    const uint32_t now_us = static_cast<uint32_t>(esp_timer_get_time());

    datastream::WireToFSilence entry = {};
    entry.timestamp_us         = batch_[datastream::kSamplesPerPacket - 1].timestamp;   // IMU clock / IMU 時計
    entry.vertical_velocity_up = control.vertical_velocity_up;
    entry.vertical_rise_m      = control.vertical_rise_m;
    entry.descent_thrust_ratio = control.blind_thrust_ratio;
    entry.tof_flags = (failsafe.tof_silent ? datastream::kToFFlagSilent : 0) |
                      (health.altitude_reliable ? datastream::kToFFlagAltitudeReliable : 0) |
                      (health.invalid_stuck ? datastream::kToFFlagInvalidStuck : 0) |
                      (isFailsafeStatusStaleForDisplay(now_us, failsafe.timestamp) ? datastream::kToFFlagStatusStale : 0);
    entry.tof_reason = failsafe.tof_reason;
    entry.mode_block = mode.mode_block;
    countDrop(builder.addEntry(datastream::kPktToFSilence, &entry, sizeof(entry)));
}

// -----------------------------------------------------------------------------
// sendStatus — standalone 1Hz status packet (0x4F, v4: v3 + diagnostics).
// sendStatus — 単独 1Hz ステータスパケット（0x4F、v4: v3＋診断値）。
// -----------------------------------------------------------------------------
void DataStream::sendStatus()
{
    const PowerData    power  = sensor_power.latest();
    const SystemMode   mode   = system_mode.latest();
    const SensorHealth health = sensor_health.latest();

    datastream::WireStatusPayload payload = {};
    payload.uptime_ms     = static_cast<uint32_t>(esp_timer_get_time() / 1000);
    payload.voltage       = power.voltage;
    payload.current_ma    = power.current;   // CW/CCW asymmetry + in-flight monitoring
    payload.flight_state  = mode.state;
    payload.sensor_health = health.healthy_mask;
    payload.eskf_status   = 0x01;   // estimator running / 推定器稼働中
    // Why the chip last reset — readable over WiFi so a crash cause (e.g. BROWNOUT
    // from motor-current sag during an oscillation) can be diagnosed without a serial
    // monitor. Constant per boot; sent every 1Hz status so any post-crash reboot shows it.
    // 直近のリセット理由。シリアル無しでも無線で墜落原因（発振時のモータ電流降下による
    // BROWNOUT 等）を診断できる。起動毎に一定で、再起動後の status に必ず乗る。
    payload.reset_reason  = static_cast<uint8_t>(esp_reset_reason());

    // Rate-PID gains for PC-side motor-command reconstruction tools.
    // PC 側のモータ指令再構成ツール用レート PID ゲイン。
    const char* names[9] = {
        "rate.roll.kp",  "rate.roll.ti",  "rate.roll.td",
        "rate.pitch.kp", "rate.pitch.ti", "rate.pitch.td",
        "rate.yaw.kp",   "rate.yaw.ti",   "rate.yaw.td",
    };
    for (int i = 0; i < 9; ++i) {
        params::get_float(names[i], payload.pid_gains[i]);
    }

    const datastream::WireStatusV4Extension extension = buildStatusExtension();
    uint8_t buffer[datastream::kStatusV4PacketSize];
    const size_t length =
        datastream::buildStatusPacketV4(buffer, status_seq_++, payload, extension);
    sendDatagram(buffer, length);
}

// -----------------------------------------------------------------------------
// buildStatusExtension — the v4 part of the status packet: ToF diagnostics, loop timing of both
// 400 Hz tasks, non-finite counters and the loss counters of the log paths. Every value is a fact
// another task published (latest()) or a counter of this class; nothing is computed here.
// buildStatusExtension — ステータスパケットの v4 部分: ToF の診断値、2 つの 400 Hz タスクのループ周期、有限で
// ない数の数え上げ、ログ経路の欠落の計数。どの値も他のタスクが発行した事実（latest()）かこのクラスの
// 計数で、ここで計算するものはない。
//
// @design requirements.md §7 — Data Stream; protocol/spec/flight_log.yaml streams tof_diagnostics, loop_timing, nonfinite, link_health [OK]
// -----------------------------------------------------------------------------
datastream::WireStatusV4Extension DataStream::buildStatusExtension() const
{
    const SensorSnapshot snap = sensor_snapshot.latest();

    datastream::WireStatusV4Extension extension = {};
    extension.tof_bottom = datastream::toWireToFDiagnostic(snap.tof_status, snap.tof_signal_rate,
                                                           snap.tof_ambient_rate, snap.tof_sigma_mm);
    // An absent front sensor keeps timestamp 0 and status 0 (a zero status would read as "valid"): send zeros only.
    // 前方センサが無ければ timestamp 0・status 0 のまま（status 0 は「有効」として解釈される）: すべて 0 のまま送る。
    if (snap.tof_front_timestamp != 0) {
        extension.tof_front = datastream::toWireToFDiagnostic(snap.tof_front_status, snap.tof_front_signal_rate,
                                                              snap.tof_front_ambient_rate, snap.tof_front_sigma_mm);
    }
    extension.imu_loop     = datastream::toWire(imu_loop_timing.latest());
    extension.control_loop = datastream::toWire(control_loop_timing.latest());
    extension.nonfinite    = datastream::toWire(nonfinite_status.latest());
    extension.link.log_stream_overflow_count = log_stream.overflowCount() - log_stream_overflow_base_;
    extension.link.send_drops         = send_drops_;
    extension.link.entry_drops        = entry_drops_;
    extension.link.text_dropped_lines = log_sink::wifiDroppedTotal();
    return extension;
}

// -----------------------------------------------------------------------------
// emitTextLog — send the ESP_LOG lines the log sink holds for the capture, as one text packet (0x51).
// Called every 50 Hz cycle; it acts on every kTextLogSendPeriodCycles-th call only (10 packets/s at most, because the
// WiFi radio is charged per sendto() call: data_stream_wire.hpp gives the basis), and sends nothing when no line is
// waiting. At most kTextLogBytesPerPacket bytes of records per packet. The lines are taken out under the sink's
// spin lock one by one; the send happens outside it, so no ESP_LOG caller ever waits for the network.
// emitTextLog — ログシンクがこの取得のために持つ ESP_LOG の行を、テキストパケット（0x51）1 個で送る。
// 50 Hz の周期ごとに呼ばれ、kTextLogSendPeriodCycles 回に 1 回だけ動く（毎秒最大 10 パケット。WiFi の電波は sendto() の呼び出し
// ごとに費用がかかるため。根拠は data_stream_wire.hpp）。待つ行が無ければ何も送らない。1 パケットのレコードは最大
// kTextLogBytesPerPacket バイト。行はシンクのスピンロックの下で 1 行ずつ取り出し、送信はその外で行うので、ESP_LOG の呼び出し側が
// ネットワークを待つことはない。
//
// @design detailed_design.md §8 — Log sink: 400 Hz tasks never wait for the console or the network [OK]
// -----------------------------------------------------------------------------
void DataStream::emitTextLog()
{
    if (++text_cycle_ < datastream::kTextLogSendPeriodCycles) {
        return;
    }
    text_cycle_ = 0;

    datastream::TextLogPacketBuilder builder;
    builder.begin(text_seq_);
    char text[log_sink::kMaxLineBytes];
    log_sink::WifiLineInfo info;
    while (true) {
        const size_t length = log_sink::takeWifiLine(text, sizeof(text), &info, builder.remainingTextBytes());
        if (length == 0) {
            break;   // ring empty, or the next line waits for the next packet / リングが空、または次の行は次のパケットを待つ
        }
        const uint8_t flags = info.truncated ? datastream::kTextFlagTruncated : 0;
        builder.addLine(info.timestamp_us, flags, static_cast<uint8_t>(info.dropped_before), text, length);
    }
    if (builder.recordCount() == 0) {
        return;
    }
    ++text_seq_;
    const size_t packet_length = builder.finish();
    sendDatagram(builder.buffer(), packet_length);
}

// -----------------------------------------------------------------------------
// sendDatagram — fire-and-forget sendto with drop counting.
// sendDatagram — 送信失敗を計数する fire-and-forget sendto。
// -----------------------------------------------------------------------------
void DataStream::sendDatagram(const uint8_t* data, size_t length)
{
    const ssize_t sent =
        ::sendto(socket_fd_, data, length, 0,
                 reinterpret_cast<const sockaddr*>(&client_), sizeof(client_));
    if (sent != static_cast<ssize_t>(length)) {
        // Count, don't retry (loss-prevention #3): the PC detects gaps via the
        // sequence counter; blocking here would lose MORE data upstream.
        // 計数のみで再送しない（欠損防止③）: 欠落は PC がシーケンスで検出する。
        // ここでブロックすると上流でより多くを失う。
        if ((++send_drops_ % 250) == 1) {
            ESP_LOGW(TAG, "sendto failed (x%lu): errno=%d",
                     static_cast<unsigned long>(send_drops_), errno);
        }
    }
}

}  // namespace sf
