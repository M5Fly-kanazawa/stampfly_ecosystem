/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Kouhei Ito
 *
 * Part of StampFly Ecosystem (vehicle firmware — host unit tests).
 * https://github.com/M5Fly-kanazawa/stampfly_ecosystem
 */

/**
 * @file test_calibration_nvs.cpp
 * @brief Host tests of how CalibrationMgr loads saved calibration from NVS, including the error paths
 *        CalibrationMgr が NVS から保存済みの校正を読む処理のホスト試験（エラーの経路を含む）
 *
 * calibration.cpp is compiled unmodified. The NVS C functions are replaced at link time by mocks/nvs_seam.cpp, which
 * forwards every call to a gMock object (NvsMock), so the tests can make NVS fail, hand back a blob of a chosen
 * size, and check that the handle is closed on every path. The in-memory NVS shim of the SILS always succeeds and
 * is therefore NOT linked here; only the clock and the log come from the SILS shims.
 * calibration.cpp は無改変でコンパイルする。NVS の C 関数はリンク時に mocks/nvs_seam.cpp に差し替え、すべての呼び出しを
 * gMock のモック（NvsMock。呼び出しを記録し、戻り値を指定できる代替オブジェクト）に渡す。これで NVS をわざと失敗させ、選んだ大きさの blob を返し、どの経路でもハンドルが閉じられる
 * ことを調べられる。SILS のインメモリ NVS のシムは常に成功するので、ここではリンクしない。時計とログだけ SILS のシムから取る。
 *
 * The mock is a StrictMock: an NVS call that a test did not expect fails the test. saveToNvs() is not tested: the
 * product has no caller of it (persistence is not wired, see the log line in CalibrationMgr::init()).
 * モックは StrictMock にする: 試験が期待していない NVS の呼び出しは試験を失敗にする。saveToNvs() は試験しない。
 * 製品に呼び出し元が無い（永続化は未配線。CalibrationMgr::init() のログの行を参照）。
 *
 * @design detailed_design.md §3 note 10 — Calibration loaded from NVS once per boot; no saved data is normal   [OK]
 * @design hardware_init.md §5 — Optional: a missing calibration is not an error                              [OK]
 * @design coding_and_education.md §2 — Bilingual comments                                                    [OK]
 */

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include "silence_firmware_log.hpp"

#include <cstring>

#include "calibration.hpp"
#include "mocks/nvs_mock.hpp"

using sf::CalibrationData;
using sf::CalibrationMgr;
using sf::test::NvsMock;
using sf::test::ScopedNvsMock;
using ::testing::_;
using ::testing::DoAll;
using ::testing::InSequence;
using ::testing::Return;
using ::testing::SetArgPointee;
using ::testing::StrEq;
using ::testing::StrictMock;

namespace {

// Where the calibration is stored: the namespace and key of calibration.cpp. They are the identity of the data in
// flash, so a change would orphan every saved calibration.
// 校正の保存先: calibration.cpp の名前空間とキー。フラッシュ上のデータの識別なので、変えると保存済みの校正がすべて
// 読めなくなる。
constexpr const char* kNamespace = "sf_cal";
constexpr const char* kKey       = "cal_data";

// The handle the mock hands out from nvs_open.
// モックが nvs_open で渡すハンドル。
constexpr nvs_handle_t kHandle = 7;

/// A calibration that differs from zero in every field, as a saved one would.
/// 保存済みのものと同じく、すべての項目がゼロでない校正。
CalibrationData savedCalibration()
{
    CalibrationData data{};
    data.gyro_bias[0]    = 0.011f;
    data.gyro_bias[1]    = -0.022f;
    data.gyro_bias[2]    = 0.033f;
    data.accel_bias[0]   = 0.15f;
    data.accel_bias[1]   = -0.25f;
    data.accel_bias[2]   = 0.35f;
    data.level_offset[0] = 0.01f;
    data.level_offset[1] = -0.02f;
    data.valid           = true;
    return data;
}

/// The nvs_get_blob answer of a stored blob: copy `size` bytes of `blob` into the caller's buffer, report `size` as
/// the stored length, and return ESP_OK. `blob` must stay alive for the test.
/// 保存された blob に対する nvs_get_blob の応答: `blob` の `size` バイトを呼び出し側のバッファへ写し、保存されている
/// 長さとして `size` を報告して ESP_OK を返す。`blob` は試験の間、破棄されずに残っていなければならない。
auto storedBlob(const CalibrationData& blob, size_t size)
{
    return [&blob, size](nvs_handle_t, const char*, void* out_value, size_t* length) {
        std::memcpy(out_value, &blob, size);
        *length = size;
        return ESP_OK;
    };
}

/// A calibration manager whose NVS is a StrictMock.
/// NVS が StrictMock の校正マネージャ。
class CalibrationNvsFixture : public ::testing::Test {
protected:
    /// Expect one successful nvs_open of the calibration namespace, read-only, handing out kHandle.
    /// 校正の名前空間の nvs_open（読み取り専用）が 1 回成功し、kHandle を渡すことを期待する。
    void expectOpenSucceeds()
    {
        EXPECT_CALL(nvs_, open(StrEq(kNamespace), NVS_READONLY, _))
            .WillOnce(DoAll(SetArgPointee<2>(kHandle), Return(ESP_OK)));
    }

    StrictMock<NvsMock> nvs_;
    ScopedNvsMock installed_{nvs_};
    CalibrationMgr manager_;
};

}  // namespace

/// init() reads NVS once: a second call does not open it again.
/// Why: the calibration is loaded once per boot; the boot path may call init() more than once.
/// init() は NVS を 1 回だけ読む。2 回目の呼び出しでは開き直さない。
/// なぜ: 校正は起動 1 回だけ読む。起動の経路は init() を複数回呼ぶことがある。
TEST_F(CalibrationNvsFixture, InitReadsNvsOnceEvenIfCalledTwice)
{
    EXPECT_CALL(nvs_, open(StrEq(kNamespace), NVS_READONLY, _)).Times(1).WillOnce(Return(ESP_ERR_NVS_NOT_FOUND));
    manager_.init();
    manager_.init();
}

/// When nvs_open fails, loadFromNvs() returns false, the data stays invalid, and no blob is read.
/// Why: a craft that never saved a calibration has no namespace; that is the normal case and must not be an error.
/// nvs_open が失敗すると、loadFromNvs() は false を返し、データは無効のまま、blob は読まない。
/// なぜ: 校正を保存したことのない機体には名前空間が無い。これは通常の場合で、エラーにしてはならない。
TEST_F(CalibrationNvsFixture, OpenFailureLeavesTheDataInvalidAndReadsNothing)
{
    for (const esp_err_t error : {ESP_ERR_NVS_NOT_FOUND, ESP_FAIL}) {
        EXPECT_CALL(nvs_, open(StrEq(kNamespace), NVS_READONLY, _)).WillOnce(Return(error));
        EXPECT_FALSE(manager_.loadFromNvs()) << "error " << error;
        EXPECT_FALSE(manager_.data().valid);
        ::testing::Mock::VerifyAndClearExpectations(&nvs_);
    }
}

/// A stored blob of the wrong size is rejected, the data is cleared, and the handle is closed.
/// Why: a blob written by another firmware version must never be reinterpreted as the current structure.
/// 大きさの違う保存済みの blob は棄却され、データは消され、ハンドルは閉じられる。
/// なぜ: 別の版のファームが書いた blob を、いまの構造体として解釈してはならない。
TEST_F(CalibrationNvsFixture, BlobOfTheWrongSizeIsRejectedAndTheHandleIsClosed)
{
    const CalibrationData stored = savedCalibration();
    InSequence in_order;
    expectOpenSucceeds();
    EXPECT_CALL(nvs_, getBlob(kHandle, StrEq(kKey), _, _))
        .WillOnce(storedBlob(stored, sizeof(CalibrationData) - 1));
    EXPECT_CALL(nvs_, close(kHandle)).Times(1);

    EXPECT_FALSE(manager_.loadFromNvs());
    EXPECT_FALSE(manager_.data().valid);
    EXPECT_EQ(0.0f, manager_.data().gyro_bias[0]);
    EXPECT_EQ(0.0f, manager_.data().level_offset[1]);
}

/// A blob of the right size whose valid flag is false is not taken as a calibration. Through init() the data ends
/// up all zero.
/// Why: valid = false is how a saved record indicates "not measured"; it must not be applied.
/// 大きさが正しくても valid が false の blob は、校正として採用されない。init() を通すと、データはすべてゼロになる。
/// なぜ: valid = false は、保存された記録が「測っていない」ことを示す方法。適用してはならない。
TEST_F(CalibrationNvsFixture, BlobWithValidFalseIsNotTaken)
{
    CalibrationData stored = savedCalibration();
    stored.valid = false;
    InSequence in_order;
    expectOpenSucceeds();
    EXPECT_CALL(nvs_, getBlob(kHandle, StrEq(kKey), _, _)).WillOnce(storedBlob(stored, sizeof(CalibrationData)));
    EXPECT_CALL(nvs_, close(kHandle)).Times(1);

    manager_.init();

    EXPECT_FALSE(manager_.data().valid);
    EXPECT_EQ(0.0f, manager_.data().gyro_bias[0]);
    EXPECT_EQ(0.0f, manager_.data().accel_bias[2]);
    EXPECT_EQ(0.0f, manager_.data().level_offset[0]);
}

/// The same blob through loadFromNvs() directly: it returns false and valid stays false. (The other fields of the
/// rejected blob stay in data(); init() clears them, see the test above.)
/// 同じ blob を loadFromNvs() に直接渡す: false を返し、valid は false のまま。（棄却された blob の他の項目は data() に
/// 残る。init() が消す。上の試験を参照。）
TEST_F(CalibrationNvsFixture, LoadFromNvsReturnsFalseForValidFalseBlob)
{
    CalibrationData stored = savedCalibration();
    stored.valid = false;
    InSequence in_order;
    expectOpenSucceeds();
    EXPECT_CALL(nvs_, getBlob(kHandle, StrEq(kKey), _, _)).WillOnce(storedBlob(stored, sizeof(CalibrationData)));
    EXPECT_CALL(nvs_, close(kHandle)).Times(1);

    EXPECT_FALSE(manager_.loadFromNvs());
    EXPECT_FALSE(manager_.data().valid);
}

/// A good blob is restored field by field, and the handle is opened, read and closed exactly once, in that order.
/// Why: the restored biases are applied to every reading of the flight; a handle left open would exhaust NVS.
/// 正しい blob は項目ごとに復元され、ハンドルはちょうど 1 回、開く・読む・閉じるの順で扱われる。
/// なぜ: 復元したバイアスは飛行中のすべての読みに適用される。閉じずに残したハンドルは NVS を使い果たす。
TEST_F(CalibrationNvsFixture, GoodBlobIsRestoredExactlyAndTheHandleClosedOnce)
{
    const CalibrationData stored = savedCalibration();
    InSequence in_order;
    expectOpenSucceeds();
    EXPECT_CALL(nvs_, getBlob(kHandle, StrEq(kKey), _, _)).WillOnce(storedBlob(stored, sizeof(CalibrationData)));
    EXPECT_CALL(nvs_, close(kHandle)).Times(1);

    manager_.init();

    const CalibrationData& restored = manager_.data();
    EXPECT_TRUE(restored.valid);
    for (int axis = 0; axis < 3; ++axis) {
        EXPECT_EQ(stored.gyro_bias[axis], restored.gyro_bias[axis]) << "gyro axis " << axis;
        EXPECT_EQ(stored.accel_bias[axis], restored.accel_bias[axis]) << "accel axis " << axis;
    }
    EXPECT_EQ(stored.level_offset[0], restored.level_offset[0]);
    EXPECT_EQ(stored.level_offset[1], restored.level_offset[1]);
}

/// When nvs_get_blob fails after a successful open, loadFromNvs() returns false and the handle is still closed.
/// Why: the key is absent until a calibration is saved; the handle must not be left open on that normal path.
/// 開くのに成功した後で nvs_get_blob が失敗すると、loadFromNvs() は false を返し、ハンドルはそれでも閉じられる。
/// なぜ: 校正を保存するまでキーは無い。その通常の経路でハンドルを閉じずに残してはならない。
TEST_F(CalibrationNvsFixture, GetBlobFailureReturnsFalseAndStillClosesTheHandle)
{
    for (const esp_err_t error : {ESP_ERR_NVS_NOT_FOUND, ESP_FAIL}) {
        InSequence in_order;
        expectOpenSucceeds();
        EXPECT_CALL(nvs_, getBlob(kHandle, StrEq(kKey), _, _)).WillOnce(Return(error));
        EXPECT_CALL(nvs_, close(kHandle)).Times(1);

        EXPECT_FALSE(manager_.loadFromNvs()) << "error " << error;
        EXPECT_FALSE(manager_.data().valid);
        ::testing::Mock::VerifyAndClearExpectations(&nvs_);
    }
}
