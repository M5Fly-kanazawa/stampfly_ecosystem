# vehicle unit tests (GoogleTest) — run on the host PC, not on the ESP32
# vehicle 単体テスト（GoogleTest）— ESP32 ではなくホスト PC 上で実行する
#
# Build and run (the same steps `sf test` performs):
# ビルドと実行（`sf test` が行うのと同じ手順）:
#   cmake -S firmware/vehicle/tests -B firmware/vehicle/tests/build
#   cmake --build firmware/vehicle/tests/build -j
#   ctest --test-dir firmware/vehicle/tests/build --output-on-failure
#
# Each test program below is one former Makefile target: the test file plus the firmware sources it
# needs, compiled unmodified. Link sets stay separate per program, so a test never sees a symbol
# that the program it checks would not have.
# 下の各試験プログラムは、以前の Makefile の 1 ターゲットに当たる: 試験ファイルと、それが必要とする
# ファームのソース（無改変）。リンクの組はプログラムごとに分けたままなので、検査対象のプログラムに
# 無いシンボルが試験から見えることはない。

cmake_minimum_required(VERSION 3.16)
project(stampfly_vehicle_tests C CXX)   # C: the vendored UWB solver / C: 取り込んだ UWB のソルバ

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# -std=c++17, not gnu++17 (as the Makefile did). / Makefile と同じく gnu++17 でなく -std=c++17。
set(CMAKE_CXX_EXTENSIONS OFF)

# ---------------------------------------------------------------------------
# GoogleTest v1.15.2, pinned by URL and SHA256 (a changed archive fails the download).
# Offline: pass -DFETCHCONTENT_SOURCE_DIR_GOOGLETEST=<path of an unpacked googletest-1.15.2>.
# GoogleTest v1.15.2。URL と SHA256 で固定（アーカイブが変わるとダウンロードが失敗する）。
# オフライン時: -DFETCHCONTENT_SOURCE_DIR_GOOGLETEST=<展開済みの googletest-1.15.2 のパス> を渡す。
# ---------------------------------------------------------------------------
include(FetchContent)
set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
# Use the same C runtime as the tests on Windows. / Windows では試験と同じ C ランタイムを使う。
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
FetchContent_Declare(
    googletest
    URL https://github.com/google/googletest/releases/download/v1.15.2/googletest-1.15.2.tar.gz
    URL_HASH SHA256=7b42b4d6ed48810c5362c265a17faebe90dc2373c885e5216439d37927f02926
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
)
FetchContent_MakeAvailable(googletest)

include(GoogleTest)
enable_testing()

# ---------------------------------------------------------------------------
# Paths / パス
# ---------------------------------------------------------------------------
set(COMPONENTS ${CMAKE_CURRENT_SOURCE_DIR}/../components)
set(SILS_COMPAT ${CMAKE_CURRENT_SOURCE_DIR}/../../../simulator/sils/compat)
set(SILS_ESP_IDF_HOST ${CMAKE_CURRENT_SOURCE_DIR}/../../../simulator/sils/esp_idf_host)

# Include set A: the local stubs (esp_log.h, esp_timer.h in this directory) and the algorithm components.
# インクルードの組 A: このディレクトリのローカルの代用（esp_log.h、esp_timer.h）とアルゴリズムのコンポーネント。
set(INCLUDES_STUB
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${COMPONENTS}/sf_math/include
    ${COMPONENTS}/sf_estimator_eskf/include
    ${COMPONENTS}/sf_controller_pid/include
    ${COMPONENTS}/sf_autotune/include
    ${COMPONENTS}/sf_core/include
    ${COMPONENTS}/sf_estimator/include
    ${COMPONENTS}/sf_controller/include
    ${COMPONENTS}/sf_state/include
    ${COMPONENTS}/sf_failsafe/include
    ${COMPONENTS}/sf_command/include
    ${COMPONENTS}/sf_takeoff_landing/include
    ${COMPONENTS}/sf_telemetry/include
)

# Include set B: the SILS host shims (virtual clock, log hook, in-memory NVS) instead of the local stubs.
# The tests directory is deliberately NOT here: its esp_log.h stub would hide the SILS one.
# インクルードの組 B: ローカルの代用でなく SILS のホスト用シム（仮想時計・ログのフック・インメモリ NVS）。
# 試験ディレクトリは意図して入れない: そこの esp_log.h の代用が SILS のものを隠してしまうため。
set(INCLUDES_SILS
    ${SILS_COMPAT}
    ${SILS_ESP_IDF_HOST}
    ${COMPONENTS}/sf_math/include
    ${COMPONENTS}/sf_core/include
    ${COMPONENTS}/sf_state/include
)
# Set B plus the failsafe component. / 組 B に failsafe コンポーネントを足したもの。
set(INCLUDES_SILS_FAILSAFE ${INCLUDES_SILS} ${COMPONENTS}/sf_failsafe/include)
# Set B plus the controller, estimator and takeoff/landing components (pid_controller.cpp needs them).
# 組 B に制御器・推定器・離着陸のコンポーネントを足したもの（pid_controller.cpp が必要とする）。
set(INCLUDES_SILS_CONTROLLER
    ${INCLUDES_SILS_FAILSAFE}
    ${COMPONENTS}/sf_controller_pid/include
    ${COMPONENTS}/sf_controller/include
    ${COMPONENTS}/sf_estimator/include
    ${COMPONENTS}/sf_estimator_eskf/include
    ${COMPONENTS}/sf_takeoff_landing/include
)

# The SILS shims that stand in for the clock, the log and the NVS. / 時計・ログ・NVS の代用になる SILS のシム。
set(SILS_SHIMS_CLOCK_LOG ${SILS_COMPAT}/clock_shim.cpp ${SILS_COMPAT}/log_shim.cpp)
set(SILS_SHIMS ${SILS_SHIMS_CLOCK_LOG} ${SILS_COMPAT}/nvs_shim.cpp)

# ---------------------------------------------------------------------------
# sf_add_test(<name> SOURCES <files...> INCLUDES <dirs...> [DEFINITIONS <defs...>])
#   Builds one test program <name> from the files, links GoogleTest, and registers every TEST in it
#   with CTest. Source paths are relative to this directory unless absolute.
#   <name> という試験プログラムをファイルから作り、GoogleTest をリンクし、その中の全 TEST を
#   CTest に登録する。ソースのパスは絶対パスでなければこのディレクトリからの相対。
# ---------------------------------------------------------------------------
function(sf_add_test name)
    cmake_parse_arguments(ARG "" "" "SOURCES;INCLUDES;DEFINITIONS" ${ARGN})
    add_executable(${name} ${ARG_SOURCES})
    target_include_directories(${name} PRIVATE ${ARG_INCLUDES})
    # _USE_MATH_DEFINES: MinGW's strict -std=c++17 hides M_PI (a POSIX/MSVC extension, not ISO C++)
    # unless this is set before <cmath> is included.
    # _USE_MATH_DEFINES: MinGW の -std=c++17 は、<cmath> を読む前にこれを定義しない限り
    # M_PI（POSIX/MSVC 拡張で ISO C++ 非標準）を隠す。
    target_compile_definitions(${name} PRIVATE _USE_MATH_DEFINES ${ARG_DEFINITIONS})
    if(MSVC)
        target_compile_options(${name} PRIVATE /W4)
    else()
        target_compile_options(${name} PRIVATE -Wall -Wextra -O2)
    endif()
    # libm is separate from libc on Linux. / Linux では libm が libc と別。
    if(UNIX)
        target_link_libraries(${name} PRIVATE m)
    endif()
    # gMock (Google Mock, shipped with GoogleTest) for the tests that replace a HAL with a mock object.
    # gMock（GoogleTest に付属）は、HAL をモックのオブジェクトに差し替える試験が使う。
    target_link_libraries(${name} PRIVATE GTest::gtest_main GTest::gmock)
    gtest_discover_tests(${name} DISCOVERY_TIMEOUT 60)
endfunction()

# ---------------------------------------------------------------------------
# Test programs on include set A (local stubs) / インクルードの組 A（ローカルの代用）の試験プログラム
# ---------------------------------------------------------------------------

# Math, ESKF core, PID, autotune, data-stream wire, Tello state, takeoff/landing (the former test_main.cpp).
# The wire test compares byte for byte with the golden files both sides share; the path is fixed here,
# so the test does not depend on the working directory.
# 数学・ESKF コア・PID・オートチューン・データストリームのワイヤ形式・Tello の状態・離着陸（旧 test_main.cpp）。
# ワイヤ形式の試験は双方が共有する golden ファイルとバイト単位で比較する。パスはここで固定するので、
# 試験は作業ディレクトリに依存しない。
sf_add_test(test_vehicle
    SOURCES test_main.cpp
        ${COMPONENTS}/sf_estimator_eskf/eskf_core.cpp
        ${COMPONENTS}/sf_autotune/autotune.cpp
        ${COMPONENTS}/sf_takeoff_landing/takeoff_landing.cpp
    INCLUDES ${INCLUDES_STUB}
    DEFINITIONS SF_TEST_GOLDEN_DIR="${CMAKE_CURRENT_SOURCE_DIR}/golden")

# Flip maneuver: ESKF attitude-correction hold + ToF re-acquisition (flip-maneuver-plan.md §3.6).
# 宙返りマニューバ: ESKF 姿勢補正ホールド + ToF 再取り込み（flip-maneuver-plan.md §3.6）。
sf_add_test(test_eskf_flip_hold
    SOURCES test_eskf_flip_hold.cpp ${COMPONENTS}/sf_estimator_eskf/eskf_core.cpp
    INCLUDES ${INCLUDES_STUB})

# UWB position aiding: room frame alignment (header-only) and the ESKF position correction (docs/plans/uwb-positioning.md).
# UWB 位置補正: 部屋座標の位置合わせ（ヘッダのみ）と、ESKF の位置の補正（docs/plans/uwb-positioning.md）。
sf_add_test(test_uwb_position
    SOURCES test_uwb_position.cpp ${COMPONENTS}/sf_estimator_eskf/eskf_core.cpp
    INCLUDES ${INCLUDES_STUB})

# UWB: a nose that does not point along room +X, found in flight (header-only).
# UWB: 部屋の +X を向いていない機首の、飛行中の検出（ヘッダのみ）。
sf_add_test(test_uwb_heading_check
    SOURCES test_uwb_heading_check.cpp
    INCLUDES ${INCLUDES_STUB})

# UWB: the vendored solver and UwbPositionSolver (sf_hal_uwb), on distances computed from known positions. The ESP-IDF
# headers named by the wrapper's header come from the SILS host shims.
# UWB: 取り込んだソルバと UwbPositionSolver（sf_hal_uwb）を、既知の位置から計算した距離で試す。ラッパのヘッダが名指しする
# ESP-IDF のヘッダは、SILS のホスト用の代わりを使う。
set(UWB_LOCALIZER ${COMPONENTS}/sf_hal_uwb/vendor/m5stamp_uwb_localizer)
sf_add_test(test_uwb_solver
    SOURCES test_uwb_solver.cpp ${COMPONENTS}/sf_hal_uwb/uwb_position_solver.cpp
        ${UWB_LOCALIZER}/uwb_loc/src/uwb_model.c
        ${UWB_LOCALIZER}/uwb_loc/src/uwb_closed_form.c
        ${UWB_LOCALIZER}/uwb_loc/src/uwb_nls.c
        ${UWB_LOCALIZER}/uwb_loc/src/uwb_ekf.c
        ${UWB_LOCALIZER}/uwb_math/src/uwb_math.c
        ${UWB_LOCALIZER}/uwb_ranging/src/uwb_ranging_anchor_table.cpp
        ${UWB_LOCALIZER}/uwb_ranging/src/uwb_ranging_mode.cpp
        ${UWB_LOCALIZER}/uwb_ranging/src/uwb_ranging_pipeline.cpp
    INCLUDES
        ${COMPONENTS}/sf_hal_uwb
        ${COMPONENTS}/sf_hal_uwb/include
        ${CMAKE_CURRENT_SOURCE_DIR}/../../../simulator/sils/esp_idf_host
        ${CMAKE_CURRENT_SOURCE_DIR}/../../../simulator/sils/compat
        ${UWB_LOCALIZER}/uwb_loc/include
        ${UWB_LOCALIZER}/uwb_loc/src
        ${UWB_LOCALIZER}/uwb_math/include
        ${UWB_LOCALIZER}/uwb_ranging/include
    DEFINITIONS UWB_MAX_ANCHORS=8 UWB_MAX_MEAS=8 UWB_ID_LEN=16)

# Flip maneuver: setpoint sequencer (flip-maneuver-plan.md §3.2/§3.5/§7); no ESP-IDF dependency.
# 宙返りマニューバ: 設定点列生成器（flip-maneuver-plan.md §3.2/§3.5/§7）。ESP-IDF 依存なし。
sf_add_test(test_flip_sequencer
    SOURCES test_flip_sequencer.cpp ${COMPONENTS}/sf_controller_pid/flip_sequencer.cpp
    INCLUDES ${INCLUDES_STUB})

# Show flight: the file, its storage, the sequence and the trajectory target.
# 演技の飛行: ファイル・保存・進行・軌道の目標。
sf_add_test(test_show_flight
    SOURCES test_show_flight.cpp
        ${COMPONENTS}/sf_show/show_file.cpp
        ${COMPONENTS}/sf_show/show_runner.cpp
        ${COMPONENTS}/sf_show/show_storage.cpp
        ${SILS_SHIMS_CLOCK_LOG}
    INCLUDES ${INCLUDES_SILS} ${SILS_ESP_IDF_HOST}
        ${COMPONENTS}/sf_show/include
        ${COMPONENTS}/sf_controller_pid/include
    DEFINITIONS SF_TEST_SHOW_DIR="${CMAKE_CURRENT_SOURCE_DIR}/shows")

# Tilt consistency monitor (detailed_design §3 note 10); sf_math is header-only.
# 傾き整合モニタ（detailed_design §3 注10）。sf_math はヘッダのみ。
sf_add_test(test_tilt_consistency
    SOURCES test_tilt_consistency.cpp ${COMPONENTS}/sf_estimator/tilt_consistency.cpp
    INCLUDES ${INCLUDES_STUB})

# Header-only logic: no extra sources. / ヘッダのみのロジック: 追加ソースなし。
sf_add_test(test_sensor_freshness SOURCES test_sensor_freshness.cpp INCLUDES ${INCLUDES_STUB})
sf_add_test(test_tof_silence SOURCES test_tof_silence.cpp INCLUDES ${INCLUDES_STUB})
sf_add_test(test_tof_health SOURCES test_tof_health.cpp INCLUDES ${INCLUDES_STUB})
sf_add_test(test_blind_landing SOURCES test_blind_landing.cpp INCLUDES ${INCLUDES_STUB})
sf_add_test(test_takeoff_policy SOURCES test_takeoff_policy.cpp INCLUDES ${INCLUDES_STUB})
sf_add_test(test_log_ring SOURCES test_log_ring.cpp INCLUDES ${INCLUDES_STUB})
sf_add_test(test_loop_timing SOURCES test_loop_timing.cpp INCLUDES ${INCLUDES_STUB})
sf_add_test(test_step_timing SOURCES test_step_timing.cpp INCLUDES ${INCLUDES_STUB})
sf_add_test(test_nonfinite_guard SOURCES test_nonfinite_guard.cpp INCLUDES ${INCLUDES_STUB})
sf_add_test(test_battery_alert_policy SOURCES test_battery_alert_policy.cpp INCLUDES ${INCLUDES_STUB})
sf_add_test(test_api_arguments SOURCES test_api_arguments.cpp INCLUDES ${INCLUDES_STUB})
sf_add_test(test_rotate_guidance SOURCES test_rotate_guidance.cpp INCLUDES ${INCLUDES_STUB})
sf_add_test(test_param_range SOURCES test_param_range.cpp INCLUDES ${INCLUDES_STUB})
sf_add_test(test_barometric_height SOURCES test_barometric_height.cpp INCLUDES ${INCLUDES_STUB})
sf_add_test(test_pid_derivative SOURCES test_pid_derivative.cpp INCLUDES ${INCLUDES_STUB})

# VL53L3CX histogram-merge setting against the ST driver's own constants (static_assert in the test).
# VL53L3CX のヒストグラム併合の設定を ST ドライバ自身の定数と照合する（試験内の static_assert）。
sf_add_test(test_tof_histogram_merge
    SOURCES test_tof_histogram_merge.cpp
    INCLUDES ${INCLUDES_STUB}
        ${COMPONENTS}/sf_hal_vl53l3cx/include
        ${COMPONENTS}/sf_hal_vl53l3cx/include/vl53lx)

# Ground-flag hysteresis and the estimator-release fact of TakeoffLandingMgr, with the real ToF sequences of the
# flights of 2026-11-23 (takeoff_tof_samples.hpp). The mock clock g_mock_esp_time_us is defined in the test itself.
# 接地フラグのヒステリシスと TakeoffLandingMgr の推定器の解除の事実。2026-11-23 の飛行の実際の ToF の列
# （takeoff_tof_samples.hpp）を含む。仮想時計 g_mock_esp_time_us は試験自身が定義する。
sf_add_test(test_takeoff_landing_release
    SOURCES test_takeoff_landing_release.cpp ${COMPONENTS}/sf_takeoff_landing/takeoff_landing.cpp
    INCLUDES ${INCLUDES_STUB})

# ---------------------------------------------------------------------------
# Test programs on the SILS host shims (include sets B..D)
# SILS のホスト用シムを使う試験プログラム（インクルードの組 B〜D）
# ---------------------------------------------------------------------------

# StateManager against the normative table (detailed_design.md §3.1); state_manager.cpp is compiled unmodified.
# 規範表（detailed_design.md §3.1）に対する StateManager。state_manager.cpp は無改変でコンパイルする。
sf_add_test(test_state_manager
    SOURCES test_state_manager.cpp
        ${COMPONENTS}/sf_state/state_manager.cpp
        ${COMPONENTS}/sf_core/params.cpp
        ${SILS_SHIMS}
    INCLUDES ${INCLUDES_SILS})

# Boot-time notices for saved parameters (param_boot_notice.hpp + the real params::init()).
# 保存済みパラメータに対する起動時の注意（param_boot_notice.hpp と実物の params::init()）。
sf_add_test(test_param_boot_notice
    SOURCES test_param_boot_notice.cpp ${COMPONENTS}/sf_core/params.cpp ${SILS_SHIMS}
    INCLUDES ${INCLUDES_SILS})

# Log sink (sf_core/log_sink.cpp); the clock and ESP_LOGx come from the SILS shims. No NVS shim is linked.
# ログシンク（sf_core/log_sink.cpp）。時計と ESP_LOGx は SILS のシムから取る。NVS のシムはリンクしない。
sf_add_test(test_log_sink
    SOURCES test_log_sink.cpp ${COMPONENTS}/sf_core/log_sink.cpp ${SILS_SHIMS_CLOCK_LOG}
    INCLUDES ${INCLUDES_SILS})

# Failsafe thresholds, and the battery threshold order (failsafe.cpp compiled unmodified).
# Failsafe の閾値と、電池閾値の順序（failsafe.cpp を無改変でコンパイル）。
sf_add_test(test_failsafe
    SOURCES test_failsafe.cpp ${COMPONENTS}/sf_failsafe/failsafe.cpp ${COMPONENTS}/sf_core/params.cpp ${SILS_SHIMS}
    INCLUDES ${INCLUDES_SILS_FAILSAFE})
sf_add_test(test_failsafe_battery_order
    SOURCES test_failsafe_battery_order.cpp ${COMPONENTS}/sf_failsafe/failsafe.cpp ${COMPONENTS}/sf_core/params.cpp ${SILS_SHIMS}
    INCLUDES ${INCLUDES_SILS_FAILSAFE})

# Tests of pid_controller.cpp compiled unmodified: heading hold through LANDING, position hold in LANDING,
# the takeoff hold target, thrust excitation.
# pid_controller.cpp を無改変でコンパイルして調べる試験: LANDING をまたぐヘディングホールド、LANDING の位置保持、
# 離陸の保持目標、推力励振。
foreach(controller_test
        test_yaw_heading_landing
        test_landing_position_hold
        test_takeoff_hold_target
        test_thrust_excitation)
    sf_add_test(${controller_test}
        SOURCES ${controller_test}.cpp
            ${COMPONENTS}/sf_controller_pid/pid_controller.cpp
            ${COMPONENTS}/sf_controller_pid/flip_sequencer.cpp
            ${COMPONENTS}/sf_core/params.cpp
            ${SILS_SHIMS}
        INCLUDES ${INCLUDES_SILS_CONTROLLER})
endforeach()

# ---------------------------------------------------------------------------
# Test programs that replace a HAL with a gMock object (mocks/). Each seam file defines the HAL class's member
# functions in place of the real driver and forwards them to a mock, the same link-time replacement the SILS uses.
# HAL を gMock のモック（呼び出しを記録し、戻り値を指定できる代替オブジェクト）に差し替える試験プログラム
# （mocks/）。差し替え用の各ファイルが、実物のドライバの代わりに HAL のクラスのメンバ関数を定義してモックに渡す。SILS と同じリンク時の差し替え。
# ---------------------------------------------------------------------------

# Actuator: the calls it makes to the motor HAL (init, arm/disarm edges, duties, halt on a failed init) and the mixer.
# Actuator: モータの HAL への呼び出し（初期化、ARM/DISARM の切り替わり、duty、初期化の失敗での停止）とミキサ。
sf_add_test(test_actuator
    SOURCES test_actuator.cpp
        ${COMPONENTS}/sf_actuator/actuator.cpp
        ${COMPONENTS}/sf_core/params.cpp
        mocks/motor_driver_seam.cpp
        mocks/task_halt.cpp
        ${SILS_SHIMS}
    INCLUDES ${INCLUDES_SILS}
        ${COMPONENTS}/sf_actuator/include
        ${COMPONENTS}/sf_hal_motor/include)

# CalibrationMgr: the stillness gate, the window checks (variance, level limit), the biases and the level offset.
# calibration.cpp is compiled unmodified on the SILS shims (in-memory NVS).
# CalibrationMgr: 静止判定、窓の検査（分散・水平の上限）、バイアス、水平オフセット。calibration.cpp は無改変で、
# SILS のシム（インメモリ NVS）の上でコンパイルする。
sf_add_test(test_calibration
    SOURCES test_calibration.cpp
        ${COMPONENTS}/sf_calibration/calibration.cpp
        ${SILS_SHIMS}
    INCLUDES ${INCLUDES_SILS}
        ${COMPONENTS}/sf_calibration/include)

# CalibrationMgr's NVS load path (open, get_blob, close; error paths) through a gMock replacement of the NVS C
# functions. nvs_shim.cpp is NOT linked (the seam defines the same symbols); the clock and the log come from the shims.
# CalibrationMgr の NVS の読み込み経路（open、get_blob、close。エラーの経路）を、NVS の C 関数の gMock の
# 差し替えで調べる。nvs_shim.cpp はリンクしない（差し替え用の .cpp が同じシンボルを定義する）。時計とログはシムから取る。
sf_add_test(test_calibration_nvs
    SOURCES test_calibration_nvs.cpp
        ${COMPONENTS}/sf_calibration/calibration.cpp
        mocks/nvs_seam.cpp
        ${SILS_SHIMS_CLOCK_LOG}
    INCLUDES ${INCLUDES_SILS}
        ${COMPONENTS}/sf_calibration/include)

# Notify: LED colour and blink per state, mode, battery and ToF warnings; buzzer sound per event; boot mute window.
# Notify: 状態・モード・電池・ToF 警告ごとの LED の色と点滅、イベントごとのブザー音、起動ミュート窓。
# task_halt.cpp supplies vTaskDelay(), which the host queue shim calls when Notify reads an empty queue.
# task_halt.cpp は vTaskDelay() を与える。Notify が空のキューを読むと、ホスト用のキューの代用がこれを呼ぶ。
sf_add_test(test_notify
    SOURCES test_notify.cpp
        ${COMPONENTS}/sf_notify/notify.cpp
        ${COMPONENTS}/sf_core/params.cpp
        mocks/led_seam.cpp
        mocks/buzzer_seam.cpp
        mocks/task_halt.cpp
        ${SILS_SHIMS}
    INCLUDES ${INCLUDES_SILS}
        ${COMPONENTS}/sf_notify/include
        ${COMPONENTS}/sf_hal_led/include
        ${COMPONENTS}/sf_hal_buzzer/include)
