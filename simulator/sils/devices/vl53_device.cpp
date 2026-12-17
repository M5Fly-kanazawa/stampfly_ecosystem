/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 * Part of StampFly Ecosystem (SILS host bench — StampFly emulator).
 */

/**
 * @file vl53_device.cpp
 * @brief VL53L3CX ToF (I2C addr 0x29 -> re-addressed to 0x30 bottom) chip model.
 *        ST BareDriver 1.2.14 in HISTOGRAM mode runs UNMODIFIED on the host.
 *        Unlike INA3221/BMP280 (8-bit register pointer), VL53 uses a 16-bit
 *        BIG-ENDIAN register index. The real driver boots, inits (reading NVM
 *        blocks we zero-fill -> it corrects fast_osc to 0xBCCC automatically), sets
 *        HISTOGRAM_LONG_RANGE, then in the ranging loop polls data-ready (0x0031,
 *        ACTIVE_LOW -> ready when bit0==0) and reads an 83-byte histogram block at
 *        0x0088 that the on-host gen4 pipeline decodes to a range. We synthesize
 *        that histogram from the down-range distance: a single peak whose
 *        center-of-mass phase encodes the range (range = 0.093994*phase, 1 bin =
 *        192.5 mm; vl53lx_core_support.c VL53LX_range_maths).
 *
 *        VL53L3CX ToF（I2C 0x29->bottom 0x30）。ST ベアドライバをホストで無改変稼働。
 *        16bit BE レジスタポインタ。実ドライバが boot/init（NVMはゼロ返しで fast_osc
 *        0xBCCC へ自動で補正）->HISTOGRAM_LONG->測定ループで data-ready(0x0031,
 *        ACTIVE_LOW)をポーリングし 0x0088 の83バイト histogram を読む。それを下向き
 *        距離から合成（距離=0.094*位相, 1bin=192.5mm）。
 *
 * @design simulator/sils/RESET_PLAN.md §E2 — I2C device model (VL53L3CX)  [--]
 */

#include "vl53_device.hpp"

#include <cmath>
#include <cstdlib>
#include <cstring>

namespace sils_vl53 {
namespace {

// Verified register facts: 0x0088 size 83 (=0xDA-0x88+1), 0x00E5 boot bit0,
// 0x0031 ACTIVE_LOW data-ready, 0x00DE osc-cal must be non-zero.
// 検証済みレジスタ事実。
constexpr uint16_t REG_SYS_STATUS  = 0x00E5;  // FIRMWARE__SYSTEM_STATUS (boot gate)
constexpr uint16_t REG_GPIO_STAT   = 0x0031;  // GPIO__TIO_HV_STATUS (data-ready)
constexpr uint16_t REG_CONFIG_START = 0x0001;  // first config register (STATIC_NVM_MANAGED): the full init-and-start block begins here
constexpr uint16_t REG_MODE_START  = 0x0087;  // SYSTEM__MODE_START (frame/measurement (re)start)
constexpr uint16_t REG_HIST        = 0x0088;  // RESULT__INTERRUPT_STATUS (histogram base)
constexpr uint16_t REG_OSC_CAL     = 0x00DE;  // RESULT__OSC_CALIBRATE_VAL (must be non-zero)
constexpr int      HIST_BYTES      = 83;      // 0x00DA - 0x0088 + 1

// Histogram synthesis constants. The runtime range slope (vl53lx_core_support.c
// VL53LX_range_maths with fast_osc=0xBCCC, gain=1987, offset=0) is 0.093994 mm per
// phase unit -> its inverse 10.639 phase units per mm. One bin = 2048 phase units =
// 192.5 mm. A clean single peak passes the gen4 sigma/signal gates.
// 距離傾き 0.093994 mm/位相 の逆数 10.639 位相/mm（1bin=192.5mm）。
constexpr float    PHASE_PER_MM = 10.639f;
constexpr uint32_t AMBIENT      = 40;     // ambient floor events / bin
constexpr uint32_t PEAK         = 2000;   // total peak amplitude over floor (split across 2 bins)

// Zero-distance phase. A real sensor's peak sits at phase = zdp + range*slope (the
// driver SUBTRACTS zdp to recover the distance). The driver computes zdp from the
// HISTOGRAM_LONG preset (vcsel period 9, cal_config__vcsel_start) in
// VL53LX_hist_calc_zero_distance_phase (vl53lx_core_support.c:165); with our
// phasecal_result__reference_phase=0 and vcsel_start=0 it lands at 22528 = 11 bins,
// deterministic and verified by smoke/vl53_probe.cpp. Synthesizing the peak at
// phase=0 (zdp=0 assumed) produced NEGATIVE ranges (status 4, OUT_OF_BOUNDS); we
// must offset by zdp so gen4's (peak_phase - zdp) is the true distance.
// 零距離位相。実センサのピークは phase = zdp + 距離*傾き に立つ（driver が zdp を引いて
// 距離を復元）。HISTOGRAM_LONG プリセットで zdp=22528=11bin（決定論的, プローブで検証）。
// zdp=0 と仮定して合成すると負レンジ（status 4）になるため zdp 分オフセットする。
constexpr float    ZERO_DIST_PHASE = 22528.0f;   // driver zdp for HISTOGRAM_LONG (= 11 bins)

// Ambient-bin strip. The HISTOGRAM_LONG preset's bin_seq is [7,0,1,2,3,4]; the 0x07
// code marks 4 ambient bins (number_of_ambient_bins=4), and the gen4 pipeline strips
// them from the FRONT of the histogram and left-shifts the bins BEFORE peak detection
// (VL53LX_hist_remove_ambient_bins, vl53lx_core_support.c:244). So a peak the driver
// should decode at OUTPUT bin Bo must be packed into the RAW buffer at Bo+4. Verified
// by smoke/vl53_probe.cpp (a raw-bin-5 peak decoded as output bin 1 → range -1828).
// 先頭 ambient bin の strip。HISTOGRAM_LONG の bin_seq=[7,0,1,2,3,4] で先頭4bin が
// ambient 扱い→ピーク検出前に左へ4シフトされる。よって driver が output bin Bo で復号
// すべきピークは RAW buffer の Bo+4 に置く（プローブで検証）。
constexpr int      AMBIENT_BIN_STRIP = 4;
// 2026-10-31: 1400 -> 1630 mm. Real flight logs (121 logs + flip_test1/2, 150k ToF samples) read
// status 0 (valid) 95-99 % of the time at 1.4-1.7 m (above ~1.7 m: 91 % at 1.7-1.8 m, 66-70 % at 1.8-2.0 m).
// The synthesis cap is the 24-bin buffer: config A (4 ambient bins stripped) can place a peak up to
// raw bin 22 + fraction, i.e. (23 - 10.5 zero-distance offset) x 192.5 mm/bin = 1636 mm; 1630 keeps the two-bin split inside the buffer
// (probed: valid, |error| <= 17 mm up to 1.63 m, invalid above). The real 1.63-2.0 m range stays unmodelled.
// 2026-10-31: 1400->1630 mm。実機ログ(121本+flip_test1/2、約15万サンプル)は 1.4-1.7 m で 95-99 % valid、
// 1.7 m 超で低下(1.7-1.8 m 91 %、1.8-2.0 m 66-70 %)。合成の上限は 24 bin バッファで 1636 mm、
// 1630 は 2 bin 分割がバッファ内に収まる値(プローブで 1.63 m まで valid・誤差 17 mm 以内)。
constexpr float    MAX_MM            = 1630.0f;

// Close-range dead zone (2026-11-09). A real sensor on the floor reports NO target: the three real flight logs
// (front_tof_poshold_yaw360, front_tof_poshold_yaw4x90, flip_test2) read status 254 with distance 0 in every
// ground state (IDLE_GROUND, ARMED_GROUND) and, after the TAKEOFF state is entered, stay invalid for 186 ms and
// 344 ms (the motors spool up while the craft is on the floor) until the FIRST valid sample at a distance of
// 0.031-0.032 m (the smallest valid distance of all the real logs is 0.031 m; no invalid sample carries a distance).
// Below that distance no return pulse can be ranged. Modelled the same way as the out-of-range case: a true
// distance below MIN_MM emits an ambient-ONLY histogram (no peak), so the driver reports "no target" (invalid) on
// the floor and the first valid sample comes after the craft has lifted off. The SILS plant rests with the sensor
// 21 mm above the floor (Plant::tof(); the decoded reading is 35 mm), i.e. inside the dead zone as the real craft
// is (its resting distance is below 31 mm), and leaves it after rising 10 mm. The scenario command `tof_deadzone 0`
// turns the model off (the behaviour before 2026-11-09).
// 近距離の不感帯（2026-11-09）。実機のセンサは床の上で「目標なし」を返す: 実機ログ 3 本（front_tof_poshold_yaw360、
// front_tof_poshold_yaw4x90、flip_test2）は、全ての地上の状態（IDLE_GROUND、ARMED_GROUND）で status 254・距離 0 を返し、
// TAKEOFF 状態に入った後も 186 ms と 344 ms（機体が床にいる間にモータが立ち上がる）無効のまま、距離 0.031〜0.032 m の
// 「最初の」有効サンプルに至る（実機ログ全体で有効な距離の最小は 0.031 m。無効サンプルは距離を持たない）。それより
// 近いと反射パルスは測距できない。範囲外の場合と同じ扱い: 真の距離が MIN_MM 未満なら ambient のみの histogram
// （ピーク無し）を出し、ドライバは床の上で「目標なし」（無効）を報告し、最初の有効サンプルは機体が離床した後に来る。
// SILS の機体モデルはセンサを床の 21 mm 上に置いて静止する（Plant::tof()。復号した読みは 35 mm）。つまり実機と同じく
// 不感帯の内側にあり（実機の静止距離は 31 mm 未満）、10 mm 上がると不感帯を出る。シナリオのコマンド `tof_deadzone 0`
// でモデルを切れる（2026-11-09 より前の挙動）。
constexpr float    MIN_MM            = 31.0f;

// Dual VCSEL-period wrap resolution (the key to DYNAMIC validity). The driver runs an
// interleaved A/B ranging: it toggles ll_state.rd_timing_status every frame
// (vl53lx_core.c:181) and decodes the histogram with vcsel_period_a (config A) or
// vcsel_period_b (config B), api_core.c:2677-2689. The two configs have DIFFERENT
// VCSEL periods, so the driver derives DIFFERENT zero-distance phases (all values below
// measured directly via smoke/vl53_probe.cpp's internal dump):
//   config A: period span 24576 (vcsel reg 9)  -> zdp = 22528  (4 ambient bins)
//   config B: period span 49152 (vcsel reg 11) -> zdp = 30720  (0 ambient bins)
// (zdp = (period + reference_phase - 2048*cal_vcsel_start) % period, core_support.c:165.
//  Feeding reference_phase=0 to both, gen4 reports zdp 22528 / 30720 respectively.)
//
// Two problems this creates when we feed an IDENTICAL histogram to both configs:
//  1. config B's valid-phase window OVERFLOWS: upper_limit = (valid_phase_high<<8) + zdp
//     = (136<<8) + 30720 = 65536, which wraps to 0 in the uint16_t of gen3.c:847 -> any
//     positive phase is flagged RANGEPHASECHECK (public OUTOFBOUNDS, status 4).
//  2. consecutive frames are in OPPOSITE configs whose zdp differs by 8192 (30720-22528),
//     so the phase-consistency check (core.c:1786, tolerance 2048) sees an 8192 phase jump
//     every frame and fails (public WRAP_TARGET, status 7) — EVEN when static. The only
//     reason a static target ever reads VALID is a downstream history recovery (UWR) that
//     needs CONSECUTIVE RANGES TO AGREE; it collapses above ~0.30 m/s of vertical motion.
//
// Fix (physically correct, mirrors real phasecal): a REAL sensor reports a per-config
// phasecal_result__reference_phase (a measured value) that pulls both configs' zdp into
// ONE reference frame. We set reference_phase=0 for both, which is the unrealistic part.
// We instead supply config B with REF_PHASE_B so its zdp lands on the SAME 22528 as
// config A: zdp_B = (49152 + 40960 - 2048) % 49152 = (30720 + 40960) % 49152 = 22528.
// Then (1) no overflow and (2) consecutive p_011 differ only by the per-frame MOTION, so
// phase-consistency passes up to ~192 mm/frame (1 bin) and gen4 returns RANGECOMPLETE(9)
// directly — no fragile UWR, so dynamic flight stays VALID.
// デュアル VCSEL period の wrap 分解能（動的 valid 性に必要な条件）。ドライバは rd_timing_status を
// 毎フレーム反転し、設定A(period span 24576→zdp22528, amb4)/設定B(period span 49152→zdp30720,
// amb0)で交互に復号。同一 histogram を両設定に送ると ①設定Bの位相窓が uint16 overflow(status4)
// ②連続フレームの zdp が 8192 食い違い位相整合が破綻(status7, 静止でも)。実機は config 毎に
// 校正された reference_phase で zdp を揃える。我々も設定Bに REF_PHASE_B を与え zdp を 22528 に統一。
constexpr uint16_t REF_PHASE_B = 40960;   // aligns config-B zdp to 22528 (= config-A zdp)

struct State {
    uint16_t ptr        = 0;          // 16-bit register pointer (write-then-read)
    uint8_t  stream     = 0xFF;       // stream_count; first MODE_START write wraps it to 0
    uint32_t frame      = 0xFFFFFFFF; // free-running frame index (first MODE_START -> 0); NON-wrapping
    float    pushed_mm  = -1.0f;      // board-pushed Plant distance [mm] (-1 = none)
    bool     silent     = false;      // fault injection: never "data ready" / 故障注入: 常に未準備
    bool     invalid    = false;      // fault injection: every sample is "no target" (invalid) / 故障注入: 全サンプルが「目標なし」（無効）
    bool     deadzone   = true;       // close-range dead zone modelled (MIN_MM) / 近距離の不感帯を模擬する（MIN_MM）
    bool     offline    = false;      // fault injection: the chip does not answer on the bus (NACK) / 故障注入: チップがバスに応答しない（NACK）
    bool     unconfigured = false;    // answers again after `offline`, but has lost its configuration until the driver's next full init-and-start write / `offline` の後に再び応答するが、ドライバの次の完全な初期化＋開始の書き込みまで設定を失っている
};
State g_st;

// Resolve the target down-range distance [mm]: the env override SILS_VL53_TEST_MM
// (cached once) wins; otherwise the last board-pushed Plant distance; otherwise 0.
// 目標下向き距離[mm]: 環境変数 SILS_VL53_TEST_MM（一回キャッシュ）が優先、無ければ
// 直近にボードが渡した Plant 距離、無ければ 0。
float target_mm()
{
    static float override_mm = -1.0f;
    static bool  checked = false;
    if (!checked) {
        checked = true;
        const char* e = std::getenv("SILS_VL53_TEST_MM");
        if (e != nullptr && e[0] != '\0') override_mm = (float)std::atof(e);
    }
    if (override_mm >= 0.0f)    return override_mm;
    if (g_st.pushed_mm >= 0.0f) return g_st.pushed_mm;
    return 0.0f;
}

// Pack a 24-bit big-endian event count into 3 bytes at d (clamped to 0..0xFFFFFF).
// 24bit BE のイベント数を3バイトに詰める。
void pack_bin(uint8_t* d, uint32_t v)
{
    if (v > 0x00FFFFFFu) v = 0x00FFFFFFu;
    d[0] = (uint8_t)((v >> 16) & 0xFF);
    d[1] = (uint8_t)((v >> 8) & 0xFF);
    d[2] = (uint8_t)(v & 0xFF);
}

// Is there NO return pulse for this true distance [mm]? Beyond the sensor's usable range, below its close-range
// dead zone, or under the `tof_invalid` fault injection.
// この真の距離 [mm] で反射パルスが「無い」か。センサの使える範囲の外、近距離の不感帯の内側、または故障注入
// `tof_invalid` の間。
bool has_no_return_pulse(float dist_mm)
{
    // Beyond the sensor's usable histogram range there is NO return pulse: a real
    // VL53L3CX reports "no target" (range_status != 0 / NumberOfObjectsFound 0), it
    // does NOT saturate to a constant distance reported as VALID. So out of range we
    // emit an ambient-ONLY histogram (no peak) — gen4 finds no object and the driver
    // flags the reading invalid, instead of feeding a bogus constant the ESKF would
    // accept as a valid altitude (which corrupts the vertical estimate — see
    // simulator/sils/docs/hover_resume.md / project_eskf_vertical_divergence).
    // 真の histogram レンジ超ではピーク無し: 実センサは no-target(status!=0)を返し、飽和定数を
    // valid と偽らない。ゆえにレンジ超では ambient のみ(ピーク無し)を出し gen4 に no-object 判定
    // させる(ESKF が偽の一定高度を信頼して鉛直推定が誤った値になるのを防ぐ)。
    // Fault injection (scenario `tof_invalid`): behave as if nothing could be ranged (a floor the
    // sensor cannot see), whatever the Plant distance. Samples keep arriving, all invalid.
    // 故障注入（シナリオ `tof_invalid`）: Plant の距離に関わらず、何も測れない（センサが見えない床）かの
    // ように振る舞う。サンプルは届き続け、全て無効。
    return (dist_mm > MAX_MM) || (g_st.deadzone && dist_mm < MIN_MM) || g_st.invalid;
}

// Build the 83-byte histogram block at 0x0088 (offset = absreg - 0x0088) from the
// target distance: an ambient floor + a sub-bin-resolved pulse whose gen4-decoded
// centroid phase encodes the range. A TWO-BIN split (b0 / b0+1, weighted by the
// fractional position) moves the centroid continuously, so the decoded range tracks
// the target to ~±17 mm (vs ±96 mm for a single symmetric peak at the nearest bin).
// range_status (off1)=0x09 (RANGECOMPLETE) avoids the RANGE_ERROR abort; the driver's
// RangeStatus upgrades to 0 (VALID) from ~frame 3 once the rolling/phase-consistency
// state settles (frames 0,1=6 NO_WRAP_CHECK, frame 2=4 transient, frame 3+=0).
// 83バイト histogram を構築。ambient floor＋サブbin分解パルス（gen4 復号重心が距離を符号化）。
// b0/b0+1 の2分割で重心を連続移動→復号レンジが ~±17mm で追従（単峰±96mm 比）。
void fill_histogram(uint8_t* d, size_t n)
{
    std::memset(d, 0, n);
    if (n < (size_t)HIST_BYTES) return;

    float dist_mm = target_mm();
    if (dist_mm < 0.0f) dist_mm = 0.0f;

    const bool out_of_range = has_no_return_pulse(dist_mm);   // no peak: invalid / ピーク無し: 無効

    // Which interleaved config will the driver decode THIS frame with? rd_timing_status
    // starts 0 (config A) for the first two frames, then toggles EVERY frame, so the
    // driver's sequence is A,A,B,A,B,A,B,… (config B = period-49152/amb0 at frames
    // 2,4,6,…). We mirror it with our own free-running, NON-wrapping frame index so the
    // phase stays locked for the whole run — using result__stream_count's parity would
    // DESYNC at its uint8 256-frame wrap (the driver's internal counter wraps 0xFF->0x80,
    // preserving parity, while d[3] wraps 0xFF->0x00). frame increments on the same
    // MODE_START write that advances stream, so the two stay in lockstep.
    // このフレームをドライバがどちらの設定で復号するか。rd_timing_status は最初の2フレームは0
    // (設定A)、以後毎フレーム反転 → A,A,B,A,B,…（設定B=period49152/amb0 は frame 2,4,6,…）。
    // d[3] のパリティは uint8 wrap で desync するため、非wrap の自前フレーム番号で位相を固定する。
    const bool config_b = (g_st.frame >= 2u) && ((g_st.frame % 2u) == 0u);
    const int  strip    = config_b ? 0 : AMBIENT_BIN_STRIP;  // ambient bins: 0 (B) vs 4 (A)

    uint32_t bins[24];
    for (int k = 0; k < 24; ++k) bins[k] = AMBIENT;

    if (!out_of_range) {
        // Phase a real sensor's return peak would sit at, in BOTH configs once we align
        // their zdp to 22528 (config B via REF_PHASE_B below): peak_phase = zdp + range.
        // gen4 strips `strip` leading ambient bins and left-shifts, so to decode the peak
        // at OUTPUT bin out_bin we pack the pulse into the RAW buffer at out_bin + strip.
        // Because both configs now share zdp=22528, the SAME peak_phase yields the same
        // decoded phase/range AND keeps consecutive-frame phase deltas down to the motion.
        // 両設定の zdp を 22528 に揃えたので peak_phase は両設定で共通。gen4 は先頭 strip 個を
        // strip+左シフトするため RAW には out_bin+strip に置く。連続フレームの位相差が motion 分
        // だけになり、位相整合チェックを通る。
        const float peak_phase = ZERO_DIST_PHASE + dist_mm * PHASE_PER_MM;
        const float fbin = (peak_phase - 1024.0f) / 2048.0f + (float)strip;

        // Sub-bin skew. A real return spreads across adjacent bins by the SPAD response;
        // gen4 recovers the phase as a centroid of the filtered pulse. We model the target
        // as a TWO-BIN split between b0 and b0+1 weighted by the fractional position frac,
        // so the decoded centroid tracks the distance CONTINUOUSLY (not just bin centers).
        // The surrounding ambient floor (below the gen4 detection threshold) is itself the
        // clean pulse edge — NO extra raised shoulders (they would distort the centroid and,
        // at frac≈0/1 where one split bin collapses to the floor, leave a 1-bin gap to the
        // shoulder that gen4 misreads as a wrap target).
        // サブbin skew。目標を b0/b0+1 に frac 比で2分割し復号重心を距離に連続追従させる。
        // 周囲の ambient floor（検出閾値以下）自体が pulse edge ＝外側 shoulder は付けない
        // （重心を歪め、frac≈0/1 の退化時に gap を生み wrap-target 誤判定を招くため）。
        int   b0   = (int)floorf(fbin);
        float frac = fbin - (float)b0;              // [0,1): centroid sits at b0 + frac
        if (b0 < strip + 1) { b0 = strip + 1; frac = 0.0f; }  // keep peak past the stripped bins
        if (b0 > 22) { b0 = 22; frac = 0.0f; }      // need b0, b0+1 within bins 0..23

        const uint32_t main_lo = (uint32_t)lrintf((float)PEAK * (1.0f - frac));
        const uint32_t main_hi = (uint32_t)lrintf((float)PEAK * frac);

        bins[b0]     = AMBIENT + main_lo;       // two-bin split → centroid at b0 + frac
        bins[b0 + 1] = AMBIENT + main_hi;
    }

    d[0] = 0x03;                    // interrupt_status (cosmetic)
    d[1] = 0x09;                    // range_status = RANGECOMPLETE (no abort)
    d[2] = 0x00;                    // report_status
    d[3] = g_st.stream;             // stream_count (advances per frame)
    d[4] = 0x00; d[5] = 0xC0;       // dss_actual_effective_spads = 192 (BE)
    for (int k = 0; k < 24; ++k) pack_bin(d + 6 + 3 * k, bins[k]);
    // phasecal_result__reference_phase (BE u16). config A: 0 -> zdp 22528. config B:
    // REF_PHASE_B -> zdp (32768 + REF_PHASE_B - 2048) % 32768 = 22528 (matches A).
    // phasecal_result__reference_phase（BE）。設定Aは0、設定Bは REF_PHASE_B で zdp を 22528 に揃える。
    const uint16_t ref_phase = config_b ? REF_PHASE_B : 0;
    d[78] = (uint8_t)(ref_phase >> 8); d[79] = (uint8_t)(ref_phase & 0xFF);
    d[80] = 0x00;                   // phasecal_result__vcsel_start = 0
    const uint8_t bin23_lsb = (uint8_t)(bins[23] & 0xFF);
    d[81] = (uint8_t)(bin23_lsb >> 2);    // BIN_23_0_MSB: reproduce bin23 low byte
    d[82] = (uint8_t)(bin23_lsb & 0x03);  // BIN_23_0_LSB
}

}  // namespace

void set_distance_mm(float mm)
{
    g_st.pushed_mm = mm;
}

void set_silent(bool silent)
{
    g_st.silent = silent;
}

void set_invalid(bool invalid)
{
    g_st.invalid = invalid;
}

void set_deadzone(bool enabled)
{
    g_st.deadzone = enabled;
}

void set_offline(bool offline)
{
    // A chip that stopped answering has lost its supply or its configuration: when it answers again it delivers no
    // sample until the firmware has re-initialised it and started ranging (the driver's full init-and-start write), so a
    // driver that was configured BEFORE the loss does not simply carry on.
    // 応答しなくなったチップは電源か設定を失っている: 再び応答するようになっても、ファームが再初期化して測距を開始する
    // （ドライバの完全な初期化＋開始の書き込み）まではサンプルを出さない。喪失の「前」に設定されたドライバが、そのまま
    // 続くことはない。
    if (g_st.offline && !offline) {
        g_st.unconfigured = true;
    }
    g_st.offline = offline;
}

// One VL53 I2C transaction. 16-bit BE register pointer in wbuf[0..1].
// VL53 の1 I2Cトランザクション。16bit BE レジスタポインタは wbuf[0..1]。
int xfer(const uint8_t* wbuf, size_t wlen, uint8_t* rbuf, size_t rlen)
{
    // Fault injection (scenario `tof_offline`): the chip does not answer at all — every transaction is NACKed, so the
    // firmware sees an I2C error on its first access, as with a sensor whose supply or bus connection is gone.
    // 故障注入（シナリオ `tof_offline`）: チップは全く応答しない — 全ての通信が NACK され、ファームは最初のアクセスで
    // I2C エラーを見る。電源やバスの接続が失われたセンサと同じ。
    if (g_st.offline) {
        return -1;
    }
    if (wbuf != nullptr && wlen >= 2) {
        g_st.ptr = (uint16_t)((wbuf[0] << 8) | wbuf[1]);
    }
    // Write-only (transmit): config writes — ACK. A real sensor latches a NEW result
    // (incrementing result__stream_count) when a measurement (re)starts. The driver
    // (re)starts ranging via init_and_start_range, which writes ONE block ending at
    // SYSTEM__MODE_START (0x0087): StartMeasurement writes 0x0001..0x0088, each
    // ClearInterruptAndStartMeasurement writes 0x0044..0x0088 — both COVER 0x0087.
    // So advance stream_count on any write that covers MODE_START (a plain register-
    // pointer match fails because the pointer is the block's first, lower, address).
    // 書き込み(config): ACK。実センサは測定(再)開始時に新結果を latch し stream_count を進める。
    // driver は init_and_start_range で MODE_START(0x0087) を末尾に含むブロックを1回書く
    // ため、0x0087 を含む書き込みで stream_count を進める（先頭ポインタは下位アドレスなので
    // 完全一致では捕捉できない）。
    if (rbuf == nullptr) {
        const uint16_t write_end = (uint16_t)(g_st.ptr + (wlen >= 2 ? wlen - 2 : 0));
        if (g_st.ptr <= REG_MODE_START && REG_MODE_START < write_end) {
            // A write that starts at the very first config register (0x0001) is the driver's FULL init-and-start
            // (StartMeasurement after a (re-)initialisation); the later ClearInterruptAndStartMeasurement writes start at
            // 0x0044. The full start restarts the driver's interleaved A/B ranging at frame 0, so the model's frame counters
            // start over with it, and it gives a chip that lost its configuration (`tof_offline`) its configuration back.
            // 先頭の設定レジスタ（0x0001）から始まる書き込みはドライバの「完全な」初期化＋開始（(再)初期化の後の
            // StartMeasurement）。その後の ClearInterruptAndStartMeasurement の書き込みは 0x0044 から。完全な開始は
            // ドライバの A/B 交互の測距を frame 0 から再開させるので、モデルのフレームカウンタもそれに合わせて数え直し、
            // 設定を失ったチップ（`tof_offline`）に設定を戻す。
            if (g_st.ptr <= REG_CONFIG_START) {
                g_st.stream = 0xFF;
                g_st.frame  = 0xFFFFFFFF;
                g_st.unconfigured = false;
            }
            g_st.stream = (uint8_t)((g_st.stream + 1) & 0xFF);  // 8-bit field for d[3]
            g_st.frame  = g_st.frame + 1u;                      // free-running; drives config A/B parity
        }
        return 0;
    }
    // Read phase.
    std::memset(rbuf, 0, rlen);
    if (g_st.ptr == REG_SYS_STATUS) {
        rbuf[0] = 0x01;                                       // boot complete (bit0=1)
    } else if (g_st.ptr == REG_GPIO_STAT) {
        // data ready (ACTIVE_LOW: bit0=0); bit0=1 = not ready, held forever while silent
        // データ準備完了（ACTIVE_LOW: bit0=0）。bit0=1 は未準備で、出力停止中はずっとこれを返す。
        rbuf[0] = (g_st.silent || g_st.unconfigured) ? 0x01 : 0x00;
    } else if (g_st.ptr == REG_OSC_CAL && rlen >= 2) {
        // RESULT__OSC_CALIBRATE_VAL (BE word) — MUST be non-zero or the driver's
        // set_inter_measurement_period_ms returns DIVISION_BY_ZERO during init. The
        // value only scales the (unused, back-to-back) inter-measurement timer.
        // 非ゼロ必須（0だと init で DIVISION_BY_ZERO）。back-to-back では未使用の計時係数。
        rbuf[0] = 0x06; rbuf[1] = 0x00;                       // 0x0600
    } else if (g_st.ptr == REG_HIST) {
        fill_histogram(rbuf, rlen);
    }
    // else: NVM/identity/config read-back → zeros (the driver recovers automatically).
    return 0;
}

}  // namespace sils_vl53
