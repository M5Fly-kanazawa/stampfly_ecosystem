/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (SILS host bench — StampFly emulator).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file rc_stdin.cpp
 * @brief Live RC-over-stdin injector implementation — see rc_stdin.hpp.
 *        RC-over-stdinライブ注入器の実装 — rc_stdin.hpp 参照。
 */

#include "rc_stdin.hpp"
#include "scenario_inject.hpp"   // sils::inject_rc / kAdcCentre / kFlagArm (SSOT builder)

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <fcntl.h>
#include <sstream>
#include <string>
#include <unistd.h>

namespace {

// -1 = disabled (SILS_EMU_RC_STDIN unset, or init() never called/failed). A
// valid fd here means the feature is live.
// -1=無効（SILS_EMU_RC_STDIN 未設定、または init() 未呼出/失敗）。有効な fd が
// 入っていれば本機能が動作中。
int g_fd = -1;

std::string g_linebuf;   // partial-line carry-over across ticks / tick跨ぎの断片行

// Persisted stick state (ADC raw, centre 2048) — held across ticks and
// re-injected at a fixed cadence regardless of how often new `rc` lines arrive.
// 保持中のスティック状態（ADC生値、中央2048）— tick を跨いで保持し、新しい `rc`
// 行の到着頻度に関わらず一定周期で再注入する。
uint16_t g_roll  = sils::kAdcCentre;
uint16_t g_pitch = sils::kAdcCentre;
uint16_t g_yaw   = sils::kAdcCentre;
uint16_t g_thr   = sils::kAdcCentre;

int64_t g_next_inject_us   = 0;    // next virtual time due for a re-injection
int64_t g_arm_pulse_until  = -1;   // ARM wire bit is high while now_us < this

bool g_quit_requested = false;

// `api <text>` injection target, registered by the firmware glue (see
// sils_rc_stdin_register_api_inject in rc_stdin.hpp). nullptr = this emulator
// target has no API task. Constant-initialised, so registration from another
// translation unit's static constructor is safe.
// `api <text>` の注入先。ファーム glue が登録する（rc_stdin.hpp の
// sils_rc_stdin_register_api_inject 参照）。nullptr＝このエミュレータターゲットに
// API タスクが無い。定数初期化のため、別翻訳単位の静的コンストラクタからの登録が安全。
void (*g_api_inject_fn)(const char*) = nullptr;

// Number of `api` lines injected during the CURRENT tick (reset every tick).
// 今回の tick で注入した `api` 行の数（tick ごとにリセット）。
int g_api_lines_this_tick = 0;

// `kill` emergency-stop state. The armed query is registered by the emulator main
// (sils_rc_stdin_set_armed_query); nullptr = unknown, which degrades `kill` to a
// single ARM pulse (never blind repeated toggling — see start_kill()).
// `kill` 非常停止の状態。ARM 状態の問い合わせ関数はエミュレータ main が登録する
// （sils_rc_stdin_set_armed_query）。nullptr＝不明。その場合 `kill` は ARM パルス 1 回に
// 縮退する（盲目的な繰り返しトグルはしない — start_kill() 参照）。
bool (*g_armed_query_fn)(void) = nullptr;
bool g_kill_pending = false;   // a `kill` is being carried out / `kill` 実行中
int  g_kill_pulses  = 0;       // ARM pulses issued for the current `kill` / 今回の `kill` で出した ARM パルス数

// Re-injection cadence: 50 Hz, matching the *.scn convention's common rc rate
// and the firmware's own command-processing rate — fast enough that a wire
// disconnect (dropped ControlPacket) never reads as "stick released" for long.
// 再注入周期: 50Hz（*.scn の一般的な rc レート、ファーム側コマンド処理レートと
// 揃える）。パケット欠落が「スティック中立」と誤認される時間を短く保つ。
constexpr int64_t kInjectPeriodUs = 20'000;

// ARM pulse hold: long enough to be seen as a clean press-then-release edge
// pair regardless of the consumer's own poll rate (stab_flight.scn's own ARM
// presses hold ~200-1000 ms for the same reason).
// ARMパルス保持時間: 受信側のポーリング周期に関わらず、明確な押下→解放の
// エッジ対として見える長さ（stab_flight.scn自身のARM押下も同じ理由で
// 約200〜1000ms保持している）。
constexpr int64_t kArmPulseUs = 300'000;

// Longest `api` text the firmware queue can hold: its slots are 64 bytes including
// the terminating NUL (kInjectLen in firmware/vehicle/tasks/api_task.cpp), so 63
// characters. A longer line is dropped whole, never truncated — a truncated
// Tello command could silently mean a different command ("forward 1000" → "forward 100").
// ファームの待ち行列に入る `api` 文字列の最大長: スロットは終端 NUL を含め 64 バイト
// （firmware/vehicle/tasks/api_task.cpp の kInjectLen）なので 63 文字。それより長い行は
// 切り詰めず丸ごと捨てる — 切り詰めた Tello コマンドは別のコマンドの意味になり得る
// （"forward 1000" → "forward 100"）。
constexpr size_t kApiInjectMaxChars = 63;

// Slots in the firmware's injection queue (kInjectSlots in api_task.cpp). The queue
// state lives in that file's anonymous namespace, so the emulator cannot read how
// full it is; the one case it CAN prove is a burst inside a single tick — the
// consumer task cannot run in between, so anything beyond this many lines in one
// tick is certain to be dropped, and is dropped here with a warning instead.
// ファームの注入待ち行列のスロット数（api_task.cpp の kInjectSlots）。行列の状態は
// そのファイルの匿名名前空間にあり、エミュレータからは充填量を読めない。証明できるのは
// 1 tick 内のバースト（その間は消費側タスクが走れない）だけで、1 tick でこの行数を超えた
// 分は確実に捨てられるため、ここで警告つきで捨てる。
constexpr int kApiQueueSlots = 8;

// `kill` (emergency stop) pulse timing. Shorter than kArmPulseUs on purpose: the
// firmware polls the ARM bit every 20 ms and the injector re-sends every 20 ms, so
// 100 ms high / 100 ms low = 5 packets each is still an unmistakable edge pair,
// while the second press of the double-press (see start_kill) lands 200 ms later
// instead of 600 ms.
// `kill`（非常停止）のパルス時間。kArmPulseUs より意図的に短い: ファームは ARM ビットを
// 20 ms ごとに読み、注入器も 20 ms ごとに再送するので、100 ms 高／100 ms 低（各 5 パケット）
// でも明確な立ち上がり→立ち下がりの対になり、2 回押しの 2 回目が 600 ms 後でなく
// 200 ms 後に届く。
constexpr int64_t kKillPulseUs = 100'000;
constexpr int64_t kKillGapUs   = 100'000;

// Most ARM pulses one `kill` may issue. The real sequence needs at most 2
// (airborne ALT/POS hold: press 1 = start auto-land, press 2 = cut); a few more
// only absorb a pulse the firmware happened to miss.
// 1 回の `kill` が出してよい ARM パルスの最大数。実際の手順は最大 2 回（空中の
// ALT/POS 保持: 1 回目＝自動着陸開始、2 回目＝停止）。それ以上は、ファームが取りこぼした
// 場合の余裕。
constexpr int kKillMaxPulses = 4;

uint16_t clamp_adc(long v)
{
    if (v < 0) return 0;
    if (v > 4095) return 4095;
    return static_cast<uint16_t>(v);
}

// Trim leading/trailing spaces and tabs.
// 前後の空白・タブを除去する。
std::string trim(const std::string& s)
{
    const char* kBlanks = " \t";
    const size_t first = s.find_first_not_of(kBlanks);
    if (first == std::string::npos) return std::string();
    const size_t last = s.find_last_not_of(kBlanks);
    return s.substr(first, last - first + 1);
}

// `api <text>`: hand <text> to the firmware's Tello-API parser (the SAME parser and
// executor a UDP command reaches; only the byte transport is bypassed).
// `api <text>`: <text> をファームの Tello API パーサへ渡す（UDP コマンドが届くのと
// 「同じ」パーサ・実行系。バイト輸送だけを迂回する）。
void handle_api_line(const std::string& text)
{
    if (text.empty()) {
        std::fprintf(stderr, "[rc_stdin] bad 'api' line (need 'api <text>')\n");
        return;
    }
    if (g_api_inject_fn == nullptr) {
        std::fprintf(stderr, "[rc_stdin] 'api' is not supported by this emulator target — dropped: %s\n",
                     text.c_str());
        return;
    }
    if (text.size() > kApiInjectMaxChars) {
        std::fprintf(stderr,
            "[rc_stdin] 'api' text too long (%zu > %zu chars) — dropped, not truncated: %s\n",
            text.size(), kApiInjectMaxChars, text.c_str());
        return;
    }
    if (g_api_lines_this_tick >= kApiQueueSlots) {
        std::fprintf(stderr,
            "[rc_stdin] 'api' burst exceeds the firmware queue (%d slots per tick) — dropped: %s\n",
            kApiQueueSlots, text.c_str());
        return;
    }
    ++g_api_lines_this_tick;
    g_api_inject_fn(text.c_str());
}

// `kill`: emulate the transmitter's emergency stop through the SAME wire the pilot
// uses — the ARM press. The firmware treats an ARM press while armed as DISARM, but
// in ALT_HOLD/POS_HOLD flight (every API flight is POS_HOLD) the FIRST press only
// starts an AUTO-LANDING, and a press while already landing is the immediate motor
// cut (state_manager.cpp requestDisarm: "pressing twice is the abort/emergency").
// A fixed double press would be wrong on the ground (disarm, then ARM again), so
// kill keeps pressing — with a release in between — only while the firmware still
// reports armed, and stops the moment it does not.
// `kill`: 送信機の非常停止を、操縦者と「同じ経路」— ARM 押下 — で模す。ファームは
// ARM 済みでの ARM 押下を DISARM として扱うが、ALT_HOLD/POS_HOLD 飛行中（API 飛行は
// すべて POS_HOLD）は 1 回目の押下は「自動着陸の開始」に過ぎず、着陸中の押下で初めて
// 即時にモータが止まる（state_manager.cpp requestDisarm:「2 回押しが中断／緊急」）。
// 固定の 2 回押しは地上では誤り（DISARM してからまた ARM してしまう）なので、kill は、
// ファームが ARM 済みと報告している間だけ、間に解放を挟んで押し続け、報告が変わった
// 瞬間にやめる。
void start_kill(int64_t now_us)
{
    if (g_armed_query_fn == nullptr) {
        // Without an armed report a repeat could re-ARM a grounded vehicle: fall
        // back to one plain press and say so.
        // ARM 状態の報告が無いと、繰り返しが地上の機体を再 ARM し得る。通常の 1 回押しに縮退し、
        // そのことを表示する。
        std::fprintf(stderr,
            "[rc_stdin] kill: no armed-state query registered — sending one ARM press only\n");
        g_arm_pulse_until = now_us + kKillPulseUs;
        return;
    }
    if (!g_armed_query_fn()) {
        std::printf("[rc_stdin] kill: already disarmed (t=%.3f)\n", (double)now_us * 1e-6);
        return;
    }
    g_kill_pending = true;
    g_kill_pulses  = 0;
}

// Advance a pending `kill` by one tick: finish if the firmware reports disarmed,
// otherwise press again once the previous press and its release gap are over.
// 保留中の `kill` を 1 tick 進める: ファームが disarmed と報告すれば完了、そうでなければ
// 前の押下とその解放の間隔が終わった時点で再び押す。
void step_kill(int64_t now_us)
{
    if (!g_kill_pending) return;

    if (!g_armed_query_fn()) {
        // Disarmed. Release a press still being held: its rising edge has normally
        // been consumed already and holding is harmless, but releasing now shrinks
        // the window in which a not-yet-polled firmware could read it as a fresh
        // press (which would ARM the grounded vehicle again).
        // disarmed になった。押下中のパルスがあれば解放する: その立ち上がりは通常は消費済みで
        // 保持しても無害だが、いま解放すれば、まだ読んでいないファームが新しい押下と誤読して
        // 接地した機体を再び ARM してしまう余地を狭められる。
        if (now_us < g_arm_pulse_until) g_arm_pulse_until = now_us;
        std::printf("[rc_stdin] kill: disarmed after %d ARM press(es) (t=%.3f)\n",
                    g_kill_pulses, (double)now_us * 1e-6);
        g_kill_pending = false;
        return;
    }
    if (now_us < g_arm_pulse_until + kKillGapUs) return;   // press or gap still running

    if (g_kill_pulses >= kKillMaxPulses) {
        std::fprintf(stderr, "[rc_stdin] kill: still armed after %d ARM presses — giving up (t=%.3f)\n",
                     g_kill_pulses, (double)now_us * 1e-6);
        g_kill_pending = false;
        return;
    }
    g_arm_pulse_until = now_us + kKillPulseUs;
    ++g_kill_pulses;
}

// Parse and act on one complete line (newline already stripped).
// 完成した1行を解釈・実行する（改行は除去済み）。
void process_line(const std::string& raw_line, int64_t now_us)
{
    std::string line = raw_line;
    if (!line.empty() && line.back() == '\r') line.pop_back();   // tolerate CRLF

    std::istringstream iss(line);
    std::string cmd;
    if (!(iss >> cmd)) return;   // blank line

    if (cmd == "rc") {
        long roll, pitch, yaw, thr;
        if (!(iss >> roll >> pitch >> yaw >> thr)) {
            std::fprintf(stderr,
                "[rc_stdin] bad 'rc' line (need <roll> <pitch> <yaw> <throttle>): %s\n",
                line.c_str());
            return;
        }
        g_roll  = clamp_adc(roll);
        g_pitch = clamp_adc(pitch);
        g_yaw   = clamp_adc(yaw);
        g_thr   = clamp_adc(thr);
    } else if (cmd == "arm" || cmd == "land" || cmd == "disarm") {
        // Same wire action regardless of the word used: a rising-then-falling
        // edge on the ARM bit. The firmware's own edge-toggle (state_task.cpp)
        // decides ARM vs DISARM from its current state — exactly like a real
        // transmitter's single momentary button.
        // 使う単語に関わらず同じ電文動作: ARMビットの立ち上がり→立ち下がり。
        // ARM/DISARM のどちらになるかはファーム自身のエッジトグル
        // （state_task.cpp）が現在状態から決める — 実機送信機の単一モーメンタリ
        // ボタンと同じ。
        g_arm_pulse_until = now_us + kArmPulseUs;
    } else if (cmd == "api") {
        // Everything after the word "api" (one separating blank dropped), verbatim:
        // "api forward 100" injects "forward 100".
        // 「api」の後ろ全体（区切りの空白 1 つを除く）をそのまま: "api forward 100" は
        // "forward 100" を注入する。
        handle_api_line(trim(line.substr(line.find(cmd) + cmd.size())));
    } else if (cmd == "kill") {
        start_kill(now_us);
    } else if (cmd == "quit") {
        g_quit_requested = true;
    } else {
        std::fprintf(stderr,
                     "[rc_stdin] unknown command '%s' (want: rc/arm/land/disarm/kill/api/quit)\n",
                     cmd.c_str());
    }
}

}  // namespace

extern "C" {

void sils_rc_stdin_init(void)
{
    if (std::getenv("SILS_EMU_RC_STDIN") == nullptr) return;   // disabled: untouched

    // Save the process's REAL stdin (terminal, or the launcher's pipe) before
    // main() repurposes STDIN_FILENO for the firmware's own CLI. Must run
    // first — see rc_stdin.hpp.
    // プロセスの実stdin（ターミナル、または起動元のpipe）を、main()がSTDIN_FILENOを
    // ファームCLI用に差し替える前に保存する。最初に呼ぶこと — rc_stdin.hpp 参照。
    int real_stdin = dup(STDIN_FILENO);
    if (real_stdin < 0) {
        std::fprintf(stderr, "[rc_stdin] dup(stdin) failed (errno=%d) — RC-over-stdin disabled\n",
                     errno);
        return;
    }
    int flags = fcntl(real_stdin, F_GETFL, 0);
    if (flags < 0 || fcntl(real_stdin, F_SETFL, flags | O_NONBLOCK) < 0) {
        std::fprintf(stderr, "[rc_stdin] fcntl(O_NONBLOCK) failed — RC-over-stdin disabled\n");
        close(real_stdin);
        return;
    }
    g_fd = real_stdin;
    std::printf("[rc_stdin] SILS_EMU_RC_STDIN enabled — reading "
                "'rc <roll> <pitch> <yaw> <throttle>' / 'arm' / 'land' / 'disarm' / 'kill' / "
                "'api <text>' / 'quit' from stdin\n");
}

void sils_rc_stdin_tick(int64_t now_us)
{
    if (g_fd < 0) return;   // disabled

    g_api_lines_this_tick = 0;   // per-tick burst counter (see handle_api_line)

    // Drain everything currently available (non-blocking) into the line buffer.
    // 現在読める分を全て（非ブロッキングで）行バッファへ取り込む。
    char chunk[256];
    for (;;) {
        ssize_t n = read(g_fd, chunk, sizeof(chunk));
        if (n > 0) {
            g_linebuf.append(chunk, static_cast<size_t>(n));
            continue;
        }
        break;   // n==0 (peer closed) or n<0 (EAGAIN/EWOULDBLOCK/other) — nothing more now
    }

    // Process every complete line; leave a trailing partial line for next tick.
    // 完成した行を全て処理。末尾の未完成行は次回に持ち越す。
    size_t pos;
    while ((pos = g_linebuf.find('\n')) != std::string::npos) {
        process_line(g_linebuf.substr(0, pos), now_us);
        g_linebuf.erase(0, pos + 1);
    }

    // Carry a pending `kill` forward (may start/stop an ARM press this tick).
    // 保留中の `kill` を進める（この tick で ARM 押下を開始／解放することがある）。
    step_kill(now_us);

    // Re-inject the persisted state at a fixed cadence, decoupled from however
    // often stdin lines actually arrive (the whole point of "held until the
    // next line" — see rc_stdin.hpp).
    // 保持中の状態を一定周期で再注入（stdin行の到着頻度から切り離す — 「次の行
    // まで保持」の要点、rc_stdin.hpp 参照）。
    if (now_us >= g_next_inject_us) {
        g_next_inject_us = now_us + kInjectPeriodUs;
        const uint8_t flags = (now_us < g_arm_pulse_until) ? sils::kFlagArm : 0;
        sils::inject_rc(g_thr, g_roll, g_pitch, g_yaw, flags);
    }
}

bool sils_rc_stdin_quit_requested(void) { return g_quit_requested; }

void sils_rc_stdin_register_api_inject(void (*fn)(const char*)) { g_api_inject_fn = fn; }

void sils_rc_stdin_set_armed_query(bool (*fn)(void)) { g_armed_query_fn = fn; }

}  // extern "C"
