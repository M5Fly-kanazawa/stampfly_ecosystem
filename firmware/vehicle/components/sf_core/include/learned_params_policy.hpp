/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file learned_params_policy.hpp
 * @brief When the values learned in flight may be written to NVS (pure decision)
 *        飛行中に学習した値を NVS へ書いてよい時機の判断（純粋な判断）
 *
 * ControlTask (400 Hz) never writes the flash: the controller hands the values it learned (hover thrust,
 * attitude trim) to the learned_params topic, and LogTask (the lowest priority) saves them following this
 * policy. A flash write stalls every task that runs from flash for its duration (27 ms was seen on the craft
 * for a 144-parameter save; the reason `param save` is refused while armed), so the policy allows a save only
 * while the craft is not armed, and only for a revision that has not been saved yet (every write wears the
 * flash: one write per flight that learned something, never one per DISARM). The decision waits a few periods
 * after the craft is disarmed, so the values of the flight that just ended have been published.
 *
 * The policy also keeps which items still have to reach NVS: the saver copies every changed value into the
 * parameter store first (RAM only, no flash), then writes the items to NVS one at a time and checks before each
 * write that the craft is still disarmed. An ARM in the middle leaves the remaining items pending; the revision
 * stays unsaved and the next DISARM writes them.
 *
 * ControlTask（400 Hz）はフラッシュを書かない: 制御器が学習した値（ホバー推力・姿勢トリム）を learned_params トピック
 * へ渡し、LogTask（最も低い優先度）がこの判断に従って保存する。フラッシュの書き込みは、その間フラッシュ上のコードで動く
 * すべてのタスクを止める（機体では 144 個のパラメータの保存で 27 ms を観測。ARM 中の `param save` を拒否する理由と同じ）。
 * そこで判断は、機体が ARM されていない間だけ、まだ保存していない版（revision）についてだけ保存を許す（書くたびに
 * フラッシュは摩耗する: 何かを学習した飛行 1 回につき 1 回で、DISARM のたびには書かない）。判断は DISARM の後、数周期待つ:
 * 終わったばかりの飛行の値が発行されているようにするため。
 *
 * 判断は、まだ NVS へ届いていない項目も覚えておく: 保存する側は、変わった値をまずすべてパラメータの保管庫へ写し
 * （RAM だけ。フラッシュは書かない）、そのあと項目を 1 つずつ NVS へ書き、書く前に毎回、機体がまだ DISARM であることを
 * 確かめる。途中で ARM が来たら残りの項目は保存待ちのまま残り、その revision は未保存のままで、次の DISARM で書かれる。
 *
 * Pure logic (no FreeRTOS, no ESP-IDF): runs in the host test (test_learned_params.cpp).
 * 純粋なロジック（FreeRTOS・ESP-IDF なし）: ホスト試験（test_learned_params.cpp）で動く。
 *
 * @design detailed_design.md §6 — Learned values are saved by LogTask while disarmed, never by ControlTask  [OK]
 */

#pragma once

#include <cstddef>
#include <cstdint>

namespace sf {

/// Decision of the save: one object, owned by the saving task (LogTask).
/// 保存の判断: 1 つだけ作り、保存するタスク（LogTask）が持つ。
class LearnedParamsPersistPolicy {
public:
    /// LogTask periods (10 ms each) the craft must stay disarmed before a save starts.
    /// 保存を始める前に、機体が DISARM のままでいなければならない LogTask の周期の数（1 周期 10 ms）。
    static constexpr uint32_t kSettlePeriods = 2;

    /// Number of learned items (hover thrust correction, roll trim, pitch trim).
    /// 学習した項目の数（ホバー推力の補正・ロールのトリム・ピッチのトリム）。
    static constexpr size_t kItemCount = 3;

    /// Call once per period. `revision` is the revision of the latest learned_params (0 = nothing learned
    /// yet); `disarmed` is true while the flight state is IDLE_GROUND or IDLE_HELD. Returns true when a
    /// save should start now.
    /// 周期ごとに 1 回呼ぶ。`revision` は最新の learned_params の revision（0 = まだ学習なし）。`disarmed` は
    /// 飛行状態が IDLE_GROUND または IDLE_HELD の間 true。今保存を始めるべきなら true を返す。
    bool shouldSave(uint32_t revision, bool disarmed)
    {
        if (revision == 0u || revision == saved_revision_ || !disarmed) {
            settled_periods_ = 0;
            return false;
        }
        if (settled_periods_ < kSettlePeriods) {
            ++settled_periods_;
        }
        return settled_periods_ >= kSettlePeriods;
    }

    /// Record that this revision is saved (every pending item reached NVS, or nothing differed).
    /// この revision を保存したと記録する（保存待ちの項目がすべて NVS へ届いた、または何も違わなかった）。
    void markSaved(uint32_t revision)
    {
        saved_revision_  = revision;
        settled_periods_ = 0;
    }

    /// The revision saved last (0 = none). / 最後に保存した revision（0 = なし）。
    uint32_t savedRevision() const { return saved_revision_; }

    /// Item `index` now has a value in the parameter store that NVS does not have yet.
    /// 項目 `index` は、NVS にまだ無い値をパラメータの保管庫に持つ。
    void markPending(size_t index)
    {
        if (index < kItemCount) {
            pending_mask_ = static_cast<uint8_t>(pending_mask_ | itemBit(index));
        }
    }

    /// Item `index` reached NVS. / 項目 `index` は NVS へ届いた。
    void clearPending(size_t index)
    {
        if (index < kItemCount) {
            pending_mask_ = static_cast<uint8_t>(pending_mask_ & ~itemBit(index));
        }
    }

    /// True while item `index` still has to be written to NVS. / 項目 `index` をまだ NVS へ書く必要があれば true。
    bool isPending(size_t index) const
    {
        return index < kItemCount && (pending_mask_ & itemBit(index)) != 0u;
    }

    /// True while any item still has to be written to NVS. / まだ NVS へ書く必要のある項目があれば true。
    bool anyPending() const { return pending_mask_ != 0u; }

private:
    /// Bit of item `index` in pending_mask_. / pending_mask_ の中の項目 `index` のビット。
    static uint8_t itemBit(size_t index) { return static_cast<uint8_t>(1u << index); }

    uint32_t saved_revision_  = 0;   // revision saved last (0 = none) / 最後に保存した revision（0 = なし）
    uint32_t settled_periods_ = 0;   // disarmed periods counted toward kSettlePeriods / kSettlePeriods へ向けて数えた DISARM の周期
    uint8_t  pending_mask_    = 0;   // bit i = item i is in RAM but not yet in NVS / ビット i = 項目 i は RAM にあり NVS にまだ無い
};

}  // namespace sf
