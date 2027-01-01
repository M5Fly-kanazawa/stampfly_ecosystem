# =============================================================================
# StampFly SILS — host build (physics-based, MuJoCo, algorithm-independent)
# StampFly SILS — ホストビルド（物理ベース・MuJoCo・アルゴリズム非依存）
#
# P1.0 deliverable: two smoke tests that de-risk the two big unknowns —
#   (1) MuJoCo builds and steps on this host   (target: mujoco_smoke)
#   (2) the firmware algorithm cores compile and run on host via interfaces
#       (target: cores_smoke)
#
# P1.0 の成果物: 2つの大きな未知を解消する最小動作確認 —
#   (1) MuJoCo がこのホストでビルド・ステップする       (target: mujoco_smoke)
#   (2) ファームのアルゴリズムコアが host 上でインターフェース経由で動く
#       (target: cores_smoke)
#
# Source of truth for the SILS design: simulator/sils/RESET_PLAN.md
# SILS 設計の正: simulator/sils/RESET_PLAN.md
# =============================================================================

cmake_minimum_required(VERSION 3.16)
project(stampfly_sils LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# Build switches — independent so cores_smoke can build without the (slow)
# MuJoCo fetch, and vice versa.
# ビルドスイッチ — 独立にして、cores_smoke を（遅い）MuJoCo 取得なしで
# ビルドできるように。逆も同様。
option(SILS_BUILD_CORES_SMOKE  "Build the firmware-cores host smoke test" ON)
option(SILS_BUILD_MUJOCO_SMOKE "Build the MuJoCo host smoke test"         ON)
option(SILS_BUILD_RTOS_SMOKE   "Build the host RTOS-emulator smoke test"  ON)
option(SILS_BUILD_FRAMES_TEST  "Build the coordinate-frames unit test"    ON)
option(SILS_BUILD_NOISE_TEST   "Build the sensor-noise (N0) unit test"    ON)

# Paths
# パス
set(VN ${CMAKE_CURRENT_SOURCE_DIR}/../../firmware/vehicle)
set(SILS_COMPAT ${CMAKE_CURRENT_SOURCE_DIR}/compat)

# -----------------------------------------------------------------------------
# Firmware algorithm cores as a host library (compiled unmodified, via the
# compat stubs). Code Identity: same sources the firmware ships.
# ファームのアルゴリズムコアを host ライブラリ化（compat 代替実装経由で無改変
# コンパイル）。Code Identity: ファームが出荷するのと同じソース。
# -----------------------------------------------------------------------------
if(SILS_BUILD_CORES_SMOKE OR SILS_BUILD_RTOS_SMOKE)
  add_library(sf_cores STATIC
    ${VN}/components/sf_estimator_eskf/eskf_estimator.cpp
    ${VN}/components/sf_estimator_eskf/eskf_core.cpp
    ${VN}/components/sf_estimator_complementary/complementary_estimator.cpp
    ${VN}/components/sf_estimator_snn/snn_estimator.cpp        # SNN attitude estimator (Stage 1 wiring, UNTRAINED — arXiv:2411.13945)
    ${VN}/components/sf_controller_pid/pid_controller.cpp
    ${VN}/components/sf_controller_pid/flip_sequencer.cpp        # FLIP sequence setpoints (FlightState::FLIP, flip-maneuver-plan.md)
    ${VN}/components/sf_controller_snn/snn_controller.cpp      # SNN attitude controller (Stage 1 wiring, UNTRAINED — arXiv:2411.13945)
    ${VN}/components/sf_snn_core/cuba_lif_layer.cpp             # CUBA-LIF neuron math shared by sf_estimator_snn/sf_controller_snn
    ${VN}/components/sf_snn_core/linear_readout.cpp             # linear spike readout shared by sf_estimator_snn/sf_controller_snn
    ${VN}/components/sf_app_hooks/app_default.cpp             # sf::app::controller/estimator/start default (rtos_smoke/hover_smoke/rate_tune compile imu_task.cpp/control_task.cpp directly, below, and both now call the app hooks)
    ${VN}/components/sf_app_hooks/stock_hooks.cpp               # sf::app::stock::controller/estimator body app_default.cpp delegates to (Phase 2)
    ${VN}/components/sf_takeoff_landing/takeoff_landing.cpp   # ToF ground/airborne detect (imu_task)
    ${VN}/components/sf_estimator/tilt_consistency.cpp        # attitude-vs-gravity monitor on the ground (imu_task)
    ${VN}/components/sf_calibration/calibration.cpp           # boot gyro/accel bias calib (imu_task)
    ${VN}/components/sf_failsafe/failsafe.cpp                 # ImuAnomalyDetector (imu_task, 400Hz impact/gyro)
    ${VN}/components/sf_core/params.cpp
    ${VN}/components/sf_core/log_sink.cpp                       # the log sink: the flight-log glue (emu_flightlog_vehicle.cpp) reads its WiFi exit as the text_log stream
    ${SILS_COMPAT}/nvs_shim.cpp
    ${SILS_COMPAT}/clock_shim.cpp
    ${SILS_COMPAT}/log_shim.cpp
    # Windows/MinGW-only compat TU (empty translation unit elsewhere): defines the
    # stdout/stderr shadow globals declared by esp_idf_host/cstdio, which is on
    # sf_cores's PUBLIC include path just below — so it reaches every consumer
    # (cores_smoke, rtos_smoke, hover_smoke, rate_tune) whenever any firmware
    # source they compile reads/writes stdout/stderr (e.g. fprintf(stderr, ...)
    # in error paths), not just emu_vehicle (which carries its own copy since
    # it doesn't link sf_cores). See esp_idf_host/cstdio for why this shadow
    # exists.
    # Windows/MinGW 限定の互換 TU（他では空翻訳単位）: esp_idf_host/cstdio が宣言する
    # stdout/stderr シャドウ変数を実体化する。同ヘッダは直下の sf_cores の PUBLIC
    # include パスにあるため、cores_smoke/rtos_smoke/hover_smoke/rate_tune が
    # コンパイルするどの firmware ソースが stdout/stderr を読み書きしても
    # （エラー経路の fprintf(stderr, ...) 等）届く — sf_cores をリンクしない
    # （自前でコピーを持つ）emu_vehicle だけではない。このシムが
    # 存在する理由は esp_idf_host/cstdio 参照。
    ${CMAKE_CURRENT_SOURCE_DIR}/esp_idf_host/win_stdio_shim.cpp
  )
  target_include_directories(sf_cores PUBLIC
    ${SILS_COMPAT}
    ${CMAKE_CURRENT_SOURCE_DIR}/esp_idf_host   # compat/esp_log.h re-exports esp_heap_caps.h (lives here)
    ${VN}/components/sf_math/include
    ${VN}/components/sf_core/include
    ${VN}/components/sf_estimator/include
    ${VN}/components/sf_estimator_eskf/include
    ${VN}/components/sf_estimator_complementary/include
    ${VN}/components/sf_estimator_snn/include
    ${VN}/components/sf_controller/include
    ${VN}/components/sf_controller_pid/include
    ${VN}/components/sf_controller_snn/include
    ${VN}/components/sf_snn_core/include
    ${VN}/components/sf_app_hooks/include      # app_hooks.hpp (sf::app::controller/estimator/start)
    ${VN}/components/sf_state/include
    ${VN}/components/sf_takeoff_landing/include
    ${VN}/components/sf_calibration/include
    ${VN}/components/sf_failsafe/include
  )
  # SILS always builds the research SNN (the firmware's CONFIG_SF_ENABLE_SNN, which
  # defaults to n on the vehicle) so estimator.type=2 / controller.type=1 keep working.
  # SILS は研究用 SNN を常にビルドする（実機ファームの CONFIG_SF_ENABLE_SNN は既定 n）
  # ので、estimator.type=2 / controller.type=1 は SILS で使える状態を保つ。
  # CONFIG_SF_ENABLE_UWB: the UWB position aiding, also off by default on the vehicle (docs/plans/uwb-positioning.md).
  # CONFIG_SF_ENABLE_UWB: UWB 位置補正。これも実機では既定で無効（docs/plans/uwb-positioning.md）。
  target_compile_definitions(sf_cores PUBLIC CONFIG_SF_ENABLE_SNN=1 CONFIG_SF_ENABLE_UWB=1)
endif()

if(SILS_BUILD_CORES_SMOKE)
  add_executable(cores_smoke smoke/cores_smoke.cpp)
  target_link_libraries(cores_smoke PRIVATE sf_cores)
endif()

# -----------------------------------------------------------------------------
# RTOS-emulator smoke: run the real ImuTask/ControlTask/StateTask on the host
# cooperative scheduler. Sensor HALs are replaced at the wrapper seam (sim_hal).
# RTOS エミュレータのスモーク: 実 ImuTask/ControlTask/StateTask をホストの
# 協調スケジューラで動かす。センサ HAL はラッパー境界で差し替え（sim_hal）。
# -----------------------------------------------------------------------------
if(SILS_BUILD_RTOS_SMOKE)
  find_package(Threads REQUIRED)

  add_executable(rtos_smoke
    smoke/rtos_smoke.cpp
    rtos/scheduler.cpp
    rtos/esp_timer_shim.cpp               # esp_timer periodic → deterministic 400Hz source
    sim_hal/sim_bmi270.cpp
    sim_hal/sim_motor_driver.cpp          # host MotorDriver stub (no driver/ledc.h)
    ${VN}/tasks/imu_task.cpp
    ${VN}/tasks/control_task.cpp
    ${VN}/tasks/state_task.cpp
    ${VN}/components/sf_state/state_manager.cpp
    ${VN}/components/sf_actuator/actuator.cpp   # real X-quad mixer (control_task wires it)
  )
  target_include_directories(rtos_smoke PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/rtos
    ${CMAKE_CURRENT_SOURCE_DIR}/sim_hal   # sim BMI270 wrapper replaces the HAL
    ${VN}/main                            # config.hpp
    ${VN}/tasks                           # tasks.hpp (sf::tasks::control_handle)
    ${VN}/components/sf_actuator/include   # actuator.hpp (mixer)
    ${VN}/components/sf_hal_motor/include  # motor_driver.hpp (stubbed by sim_hal)
  )
  target_link_libraries(rtos_smoke PRIVATE sf_cores Threads::Threads)
endif()

# -----------------------------------------------------------------------------
# MuJoCo smoke (fetches MuJoCo 3.9.0 the first time — can take a few minutes).
# MuJoCo スモーク（初回は MuJoCo 3.9.0 を取得 — 数分かかることがある）。
# -----------------------------------------------------------------------------
if(SILS_BUILD_MUJOCO_SMOKE)
  include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/mujoco.cmake)

  add_executable(mujoco_smoke smoke/mujoco_smoke.cpp)
  target_link_libraries(mujoco_smoke PRIVATE mujoco)

  # Physics smoke: StampFly model hovers; built-in sensors agree with the
  # StampFly frame convention via the frames module.
  # 物理スモーク: StampFly モデルがホバーし、内蔵センサが frames 経由で一致。
  add_executable(physics_smoke smoke/physics_smoke.cpp)
  target_include_directories(physics_smoke PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/frames
    ${VN}/components/sf_math/include
  )
  target_link_libraries(physics_smoke PRIVATE mujoco)

  # Mesh inspector: print mesh Z-extents / radius profiles (for placing visual
  # meshes — motor-can top, prop hub, etc.).
  # メッシュ検査: メッシュの Z 範囲・半径プロファイルを表示（視覚メッシュの
  # 配置用 — モータ缶上面・プロペラハブ等）。
  add_executable(mesh_inspect smoke/mesh_inspect.cpp)
  target_link_libraries(mesh_inspect PRIVATE mujoco)

  # Plant smoke: the SILS physics plant (motor model + truth + synthetic FRD
  # sensors) hovers and its synthetic sensors agree with physics truth.
  # プラントスモーク: SILS 物理プラント（モータモデル＋真値＋合成 FRD センサ）が
  # ホバーし、合成センサが物理真値と一致する。
  add_executable(plant_smoke smoke/plant_smoke.cpp plant/plant.cpp)
  target_include_directories(plant_smoke PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/plant
    ${CMAKE_CURRENT_SOURCE_DIR}/frames
    ${VN}/components/sf_math/include
    ${VN}/components/sf_core/include   # data_types.hpp (header-only)
  )
  target_link_libraries(plant_smoke PRIVATE mujoco)

  # Closed-loop hover (P1.2c / gate G3): the real firmware loop on the RTOS
  # emulator + the MuJoCo Plant closing the loop. Needs both the RTOS infra
  # (sf_cores + threads + esp_timer shim) and MuJoCo.
  # 閉ループホバー（P1.2c / 判定 G3）: RTOS エミュレータ上の実ファームループ＋
  # MuJoCo Plant でループを閉じる。RTOS インフラと MuJoCo の両方が必要。
  find_package(Threads REQUIRED)
  add_executable(hover_smoke
    smoke/hover_smoke.cpp
    plant/plant.cpp
    rtos/scheduler.cpp
    rtos/esp_timer_shim.cpp
    sim_hal/sim_bmi270.cpp
    sim_hal/sim_motor_driver.cpp
    ${VN}/tasks/imu_task.cpp
    ${VN}/tasks/control_task.cpp
    ${VN}/tasks/state_task.cpp
    ${VN}/components/sf_state/state_manager.cpp
    ${VN}/components/sf_actuator/actuator.cpp
    devices/emu_flightlog.cpp          # StampFly flight-log v1 bundle recorder (SILS_EMU_FLIGHTLOG / out_dir/flightlog)
    devices/emu_flightlog_vehicle.cpp  # vehicle-topic glue (imu/attitude/posvel/rate_ref/motor/ctrl_output/...)
  )
  target_include_directories(hover_smoke PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/rtos
    ${CMAKE_CURRENT_SOURCE_DIR}/sim_hal
    ${CMAKE_CURRENT_SOURCE_DIR}/plant
    ${CMAKE_CURRENT_SOURCE_DIR}/frames
    ${CMAKE_CURRENT_SOURCE_DIR}/devices
    ${VN}/main
    ${VN}/tasks
    ${VN}/components/sf_actuator/include
    ${VN}/components/sf_hal_motor/include
    ${VN}/components/sf_math/include
    ${VN}/components/sf_core/include
  )
  target_link_libraries(hover_smoke PRIVATE sf_cores Threads::Threads mujoco)

  # Rate-loop tuning harness: yaw-rate step with runtime-injected gains, for the
  # SILS-backed recalibration sweep. Same wiring as hover_smoke.
  # レートループ調整試験プログラム: 実行時注入ゲインでヨーレートステップ。掃引用。
  add_executable(rate_tune
    smoke/rate_tune.cpp
    plant/plant.cpp
    rtos/scheduler.cpp
    rtos/esp_timer_shim.cpp
    sim_hal/sim_bmi270.cpp
    sim_hal/sim_motor_driver.cpp
    ${VN}/tasks/imu_task.cpp
    ${VN}/tasks/control_task.cpp
    ${VN}/tasks/state_task.cpp
    ${VN}/components/sf_state/state_manager.cpp
    ${VN}/components/sf_actuator/actuator.cpp
  )
  target_include_directories(rate_tune PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/rtos
    ${CMAKE_CURRENT_SOURCE_DIR}/sim_hal
    ${CMAKE_CURRENT_SOURCE_DIR}/plant
    ${CMAKE_CURRENT_SOURCE_DIR}/frames
    ${VN}/main
    ${VN}/tasks
    ${VN}/components/sf_actuator/include
    ${VN}/components/sf_hal_motor/include
    ${VN}/components/sf_math/include
    ${VN}/components/sf_core/include
  )
  target_link_libraries(rate_tune PRIVATE sf_cores Threads::Threads mujoco)
endif()

# -----------------------------------------------------------------------------
# Coordinate-frames unit test: the ONLY coordinate transform in the SILS.
# 座標系の単体テスト: SILS で唯一の座標変換。
# -----------------------------------------------------------------------------
if(SILS_BUILD_FRAMES_TEST)
  add_executable(frames_test frames/frames_test.cpp)
  target_include_directories(frames_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/frames
    ${VN}/components/sf_math/include   # header-only Vec3/Quat
  )
endif()

# -----------------------------------------------------------------------------
# Sensor-noise (N0) unit test: white σ, off=clean, startup bias, RW √t,
# determinism. Physics-free (no MuJoCo) — tests SensorNoise in isolation.
# センサノイズ(N0)単体テスト: 白色σ・off=クリーン・起動バイアス・RW√t・決定論。
# 物理非依存（MuJoCo 不要）— SensorNoise 単体を検証。
# -----------------------------------------------------------------------------
if(SILS_BUILD_NOISE_TEST)
  add_executable(noise_test smoke/noise_test.cpp)
  target_include_directories(noise_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/plant)
endif()

# -----------------------------------------------------------------------------
# StampFly Emulator — run the REAL firmware app_main() on the host.
#
# The ESP-IDF host platform (esp_idf_host/ + compat/) replaces the SoC; the
# StampFly chips/board are emulated as virtual devices (E1+). The firmware is
# compiled UNMODIFIED and firmware-agnostic (E5 proved this by building the
# frozen legacy firmware/vehicle_old the same way before it was removed
# 2026-09-13; firmware/workshop below is the current second target). E0 goal:
# app_main() links and all 14 tasks run on the cooperative scheduler. The shim
# chain is C++-only (esp_err.h uses <cstdint>), so the .c HAL/driver sources
# are compiled as C++.
#
# StampFly エミュレータ — 実ファームの app_main() をホストで動かす。esp_idf_host/＋
# compat/ が SoC を肩代わりし、チップ/ボードは仮想デバイス（E1+）。ファームは無改変・
# ファーム非依存（E5 で firmware/vehicle_old も同様にビルドして実証したが、
# 同ファームは2026-09-13に削除済み。以後の2本目ターゲットは下記 firmware/workshop）。
# .c も C++ としてコンパイル。
# -----------------------------------------------------------------------------
option(SILS_BUILD_EMU "Build the StampFly emulator (real firmware app_main on host)" ON)
if(SILS_BUILD_EMU)
  find_package(Threads REQUIRED)
  set(EMU_HOST ${CMAKE_CURRENT_SOURCE_DIR}/esp_idf_host)

  # Windows/MinGW-only compat TU: defines the stdout/stderr shadow globals
  # declared by esp_idf_host/cstdio (see that header for why). Empty
  # translation unit on non-Windows hosts, so it is harmless to always list.
  # Windows/MinGW 限定の互換 TU: esp_idf_host/cstdio が宣言する stdout/stderr
  # シャドウ変数を実体化する（理由は同ヘッダ参照）。非 Windows では空の翻訳単位
  # になるので常に列挙して無害。
  set(EMU_WIN_COMPAT_SRCS ${EMU_HOST}/win_stdio_shim.cpp)

  # All firmware sources under main/tasks/components, EXCLUDING the VL53L3CX
  # vendor docs/ (STM32 CubeIDE examples) and any examples/tests/build output.
  # main/tasks/components の全ソース。VL53 の docs/（STM32例）・examples/test は除外。
  file(GLOB_RECURSE EMU_FW_SRCS CONFIGURE_DEPENDS
       ${VN}/main/*.cpp ${VN}/main/*.c
       ${VN}/tasks/*.cpp ${VN}/tasks/*.c
       ${VN}/components/*.cpp ${VN}/components/*.c)
  list(FILTER EMU_FW_SRCS EXCLUDE REGEX "/(docs|examples|test|build)/|_test\\.|/CubeIDE")
  # The UWB radio is not simulated: devices/uwb_tag_sim.cpp replaces the driver. It answers "no module", or gives UwbTask
  # simulated distances (scenario `uwb_range`), from which the firmware's own solver computes the position.
  # UWB の無線は模擬しない: devices/uwb_tag_sim.cpp がドライバを置き換える。「モジュールなし」と答えるか、模擬した距離を
  # UwbTask に渡す（シナリオ `uwb_range`）。位置は、その距離からファーム自身のソルバが計算する。
  list(FILTER EMU_FW_SRCS EXCLUDE REGEX "/components/sf_hal_uwb/")
  set(UWB_LOCALIZER ${VN}/components/sf_hal_uwb/vendor/m5stamp_uwb_localizer)
  add_library(uwb_position_solver STATIC
    ${VN}/components/sf_hal_uwb/uwb_position_solver.cpp
    ${UWB_LOCALIZER}/uwb_loc/src/uwb_model.c
    ${UWB_LOCALIZER}/uwb_loc/src/uwb_closed_form.c
    ${UWB_LOCALIZER}/uwb_loc/src/uwb_nls.c
    ${UWB_LOCALIZER}/uwb_loc/src/uwb_ekf.c
    ${UWB_LOCALIZER}/uwb_math/src/uwb_math.c
    ${UWB_LOCALIZER}/uwb_ranging/src/uwb_ranging_anchor_table.cpp
    ${UWB_LOCALIZER}/uwb_ranging/src/uwb_ranging_mode.cpp
    ${UWB_LOCALIZER}/uwb_ranging/src/uwb_ranging_pipeline.cpp)
  target_include_directories(uwb_position_solver BEFORE PUBLIC
    ${EMU_HOST} ${SILS_COMPAT} ${CMAKE_CURRENT_SOURCE_DIR}/rtos
    ${VN}/components/sf_hal_uwb ${VN}/components/sf_hal_uwb/include
    ${UWB_LOCALIZER}/uwb_loc/include ${UWB_LOCALIZER}/uwb_loc/src
    ${UWB_LOCALIZER}/uwb_math/include ${UWB_LOCALIZER}/uwb_ranging/include)
  target_compile_definitions(uwb_position_solver PUBLIC UWB_MAX_ANCHORS=8)   # as the Kconfig default of the vehicle / 機体の Kconfig の既定と同じ

  # The C HAL/driver sources (BMI270, PMW3901, VL53L3CX BareDriver) compile as C
  # against the C-compatible host shims — exactly as on real ESP-IDF. The .cpp
  # firmware compiles as C++. (Earlier attempt compiled .c as C++ and hit
  # extern "C" + C++-stdlib clashes; C-compiling the C drivers is the right fix.)
  # C の HAL/ドライバは C 互換シムに対し C でコンパイル（実 ESP-IDF と同じ）。
  set(CMAKE_C_STANDARD 11)

  # Public include dirs of every component + the driver-internal subdirs.
  # 各コンポーネントの公開 include ＋ ドライバ内部の src サブディレクトリ。
  file(GLOB EMU_FW_INCS LIST_DIRECTORIES true ${VN}/components/*/include)
  list(APPEND EMU_FW_INCS
       ${VN}/components/sf_hal_vl53l3cx/include/vl53lx
       ${VN}/components/sf_hal_vl53l3cx/src
       ${VN}/components/sf_hal_vl53l3cx/src/vl53lx
       ${VN}/components/sf_hal_bmi270/src
       ${VN}/components/sf_hal_pmw3901/src
       ${VN}/main ${VN}/tasks
       ${CMAKE_CURRENT_SOURCE_DIR}/../../firmware/common/protocol/include)  # shared protocol (sf_comm)

  # Application sources (SF_APP_DIR, see docs/plans/sf-app-sils-plan.md Phase 1):
  # copy EMU_FW_SRCS into EMU_VEHICLE_SRCS before substituting so EMU_WS_SRCS
  # (emu_workshop, below) — derived from the ORIGINAL EMU_FW_SRCS — is unaffected;
  # workshop always keeps the default app hooks.
  # アプリソース（SF_APP_DIR）: EMU_FW_SRCS を EMU_VEHICLE_SRCS へコピーしてから
  # 差し替える。下の EMU_WS_SRCS（emu_workshop）は「元の」EMU_FW_SRCS から作られる
  # ため影響を受けない — workshop は常に既定のアプリフックを使う。
  set(EMU_VEHICLE_SRCS ${EMU_FW_SRCS})
  if(SF_APP_DIR)
    list(FILTER EMU_VEHICLE_SRCS EXCLUDE REGEX "/sf_app_hooks/app_default\\.cpp$")
    file(GLOB SF_APP_SRCS CONFIGURE_DEPENDS "${SF_APP_DIR}/*.cpp")
    if(NOT SF_APP_SRCS)
      message(FATAL_ERROR "SF_APP_DIR=${SF_APP_DIR} contains no *.cpp")
    endif()
    list(APPEND EMU_VEHICLE_SRCS ${SF_APP_SRCS})
    message(STATUS "[emu_vehicle] Application sources from ${SF_APP_DIR}")
  endif()

  add_executable(emu_vehicle
    ${CMAKE_CURRENT_SOURCE_DIR}/emu/emu_main.cpp
    ${EMU_VEHICLE_SRCS}
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/vl53_platform_glue.c  # missing fw platform fn
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/virtual_board.cpp     # E1: BMI270 + motors → Plant
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/vl53_device.cpp       # E2: VL53L3CX ToF chip model
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/pmw3901_device.cpp    # PMW3901 optical-flow chip model
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/espnow_hub.cpp        # shared ESP-NOW hub (comm.cpp uses it)
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/emu_record.cpp        # recorder (passive; hub records frames)
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/emu_flightlog.cpp          # StampFly flight-log v1 bundle recorder (SILS_EMU_FLIGHTLOG)
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/emu_flightlog_vehicle.cpp # vehicle-topic glue (imu/attitude/posvel/rate_ref/motor/ctrl_output/...)
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/emu_vehicle_glue.cpp  # ApiTask scenario-injection registration
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/scenario.cpp          # P8: *.scn scripted-input driver
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/uwb_source.cpp        # scenario `uwb`: simulated UWB fixes → sensor_uwb
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/uwb_tag_sim.cpp       # UWB driver stand-in: no module, or simulated distances (scenario `uwb_range`)
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/scenario_inject.cpp   # P8: 14B ControlPacket builder (SSOT)
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/console_feeder.cpp    # P8: scripted console bytes → stdin
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/esp_console_shim.cpp  # Phase 6: CLI console registry (cli_task)
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/emu_realtime.cpp      # P6 stage 1: wall-clock pacing (SILS_EMU_REALTIME)
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/rc_stdin.cpp          # P6 stage 1: live RC-over-stdin (SILS_EMU_RC_STDIN)
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/lockstep_bridge.cpp   # external loop in step with the virtual clock (SILS_EMU_BRIDGE_OUT/IN)
    plant/plant.cpp                                           # MuJoCo physics plant
    rtos/scheduler.cpp
    rtos/esp_timer_shim.cpp
    compat/clock_shim.cpp
    compat/log_shim.cpp
    compat/nvs_shim.cpp
    ${EMU_WIN_COMPAT_SRCS})
  # esp_idf_host + compat FIRST so the shim headers win over anything else.
  # esp_idf_host ＋ compat を最優先にしてシムヘッダを優先解決させる。
  target_include_directories(emu_vehicle BEFORE PRIVATE
    ${EMU_HOST} ${SILS_COMPAT} ${CMAKE_CURRENT_SOURCE_DIR}/rtos
    ${CMAKE_CURRENT_SOURCE_DIR}/plant ${CMAKE_CURRENT_SOURCE_DIR}/frames
    ${CMAKE_CURRENT_SOURCE_DIR}/devices ${EMU_FW_INCS})
  target_link_libraries(emu_vehicle PRIVATE Threads::Threads mujoco uwb_position_solver)
  # Same SNN switch as sf_cores above (these executables compile stock_hooks.cpp themselves).
  # 上の sf_cores と同じ SNN の切り替え（これらは stock_hooks.cpp を自前でコンパイルする）。
  # CONFIG_SF_ENABLE_UWB: the UWB position aiding, also off by default on the vehicle (docs/plans/uwb-positioning.md).
  # CONFIG_SF_ENABLE_UWB: UWB 位置補正。これも実機では既定で無効（docs/plans/uwb-positioning.md）。
  target_compile_definitions(emu_vehicle PRIVATE CONFIG_SF_ENABLE_SNN=1 CONFIG_SF_ENABLE_UWB=1)
  if(SF_APP_DIR)
    target_include_directories(emu_vehicle PRIVATE ${SF_APP_DIR})
  endif()

  # ---------------------------------------------------------------------------
  # Second firmware: firmware/workshop (rebuilt 2026-07-18 on the vehicle
  # component base — R12, workshop_migration.md §8). Task table is IDENTICAL to
  # emu_vehicle EXCEPT ControlTask: firmware/workshop/main/workshop_control_task.cpp
  # (WorkshopControlTask) replaces vehicle/tasks/control_task.cpp and calls the
  # learner's setup()/loop_400Hz() (main/user_code.cpp, copied by `sf lesson
  # switch`) instead of running sf::PidController — every other task (ImuTask,
  # StateTask, sensors, comm, ...) is the SAME vehicle source, unmodified. This
  # gives Code Identity for the LEARNER's own control law, not just the
  # firmware's: the exact student/solution.cpp that gets flashed to hardware
  # runs here and closes the loop through the same MuJoCo Plant as emu_vehicle.
  # emu_main.cpp / devices/emu_vehicle_glue.cpp are reused UNCHANGED — both only
  # touch generic vehicle topics (sf::estimate_state, sf::system_mode, ...)
  # populated by the reused sensor/state tasks, with no PID-controller-specific
  # assumption, so they need no workshop-specific counterpart.
  #
  # 3本目: firmware/workshop（2026-07-18 に vehicle のコンポーネント基盤上に
  # 再構築済み — 横断ルール R12、workshop_migration.md §8）。タスク表は
  # emu_vehicle と同一で ControlTask のみ例外:
  # firmware/workshop/main/workshop_control_task.cpp（WorkshopControlTask）が
  # vehicle/tasks/control_task.cpp を置き換え、sf::PidController の代わりに学習者の
  # setup()/loop_400Hz()（`sf lesson switch` がコピーする main/user_code.cpp）を
  # 呼ぶ — それ以外の全タスク（ImuTask・StateTask・センサ・通信…）は同一の vehicle
  # ソースを無改変で再利用する。これによりファーム自体だけでなく「学習者自身の
  # 制御則」の Code Identity が実証される: 実機に書き込まれるのと同じ
  # student/solution.cpp がここで動き、emu_vehicle と同じ MuJoCo Plant でループを
  # 閉じる。emu_main.cpp / devices/emu_vehicle_glue.cpp はそのまま再利用する —
  # どちらも汎用の vehicle トピック（sf::estimate_state, sf::system_mode 等、
  # 再利用センサ/状態タスクが発行）しか触れず PID コントローラ固有の前提が無いため、
  # workshop 専用版は不要。
  # ---------------------------------------------------------------------------
  set(WS ${CMAKE_CURRENT_SOURCE_DIR}/../../firmware/workshop)

  # Auto-bootstrap main/user_code.cpp from the Lesson 0 seed if absent — same
  # first-configure convenience as firmware/workshop/main/CMakeLists.txt (the
  # real firmware build), so `sf sils build --target workshop` also works on a
  # fresh checkout before any `sf lesson switch` has run. Gitignored (see
  # firmware/workshop/.gitignore); NOT overwritten if it already exists (`sf
  # lesson switch` owns overwriting it thereafter).
  # main/user_code.cpp が無ければ Lesson 0 テンプレートから生成する — 実ファーム
  # ビルド（firmware/workshop/main/CMakeLists.txt）と同じ初回配慮。`sf lesson
  # switch` が一度も動いていないチェックアウトでも `sf sils build --target
  # workshop` が動く。gitignore 対象（firmware/workshop/.gitignore 参照）で
  # 既存ファイルは上書きしない（以後の上書きは `sf lesson switch` の役目）。
  set(WS_USER_CODE "${WS}/main/user_code.cpp")
  set(WS_USER_CODE_SEED "${WS}/lessons/lesson_00_setup/student.cpp")
  if(NOT EXISTS "${WS_USER_CODE}" AND EXISTS "${WS_USER_CODE_SEED}")
    configure_file("${WS_USER_CODE_SEED}" "${WS_USER_CODE}" COPYONLY)
    message(STATUS "[sils] Bootstrapped ${WS_USER_CODE} from Lesson 0 template")
  endif()

  # Reuse EMU_FW_SRCS (vehicle main+tasks+components, already filtered for
  # docs/examples/test/build/CubeIDE) minus vehicle/main/main.cpp (own app_main)
  # and tasks/control_task.cpp + tasks/tasks.cpp (own ControlTask + start_all) —
  # the exact same exclusion firmware/workshop/main/CMakeLists.txt makes for the
  # real firmware build.
  # EMU_FW_SRCS（vehicle の main+tasks+components、docs/examples/test/build/
  # CubeIDE 除外済み）を再利用し、vehicle/main/main.cpp（自前 app_main を持つため）と
  # tasks/control_task.cpp + tasks/tasks.cpp（自前 ControlTask + start_all を
  # 持つため）を除く — 実ファームビルド（firmware/workshop/main/CMakeLists.txt）と
  # 全く同じ除外。
  set(EMU_WS_SRCS ${EMU_FW_SRCS})
  list(FILTER EMU_WS_SRCS EXCLUDE REGEX "/main/main\\.cpp$|/tasks/(control_task|tasks)\\.cpp$")

  add_executable(emu_workshop
    ${CMAKE_CURRENT_SOURCE_DIR}/emu/emu_main.cpp               # unchanged — reads generic vehicle topics only
    ${EMU_WS_SRCS}
    ${WS}/main/workshop_main.cpp        # app_main (5-phase boot, ControlTask -> WorkshopControlTask)
    ${WS}/main/workshop_tasks.cpp       # sf::workshop_tasks::start_all()
    ${WS}/main/workshop_control_task.cpp # WorkshopControlTask (calls learner setup()/loop_400Hz())
    ${WS}/main/workshop_api.cpp         # ws::* implementation
    ${WS}/main/user_code.cpp            # learner code (bootstrapped above; overwritten by `sf lesson switch`)
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/vl53_platform_glue.c  # missing fw platform fn
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/virtual_board.cpp     # E1: BMI270 + motors → Plant
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/vl53_device.cpp       # E2: VL53L3CX ToF chip model
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/pmw3901_device.cpp    # PMW3901 optical-flow chip model
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/espnow_hub.cpp        # shared ESP-NOW hub (comm.cpp uses it)
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/emu_record.cpp        # recorder (passive; hub records frames)
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/emu_flightlog.cpp          # StampFly flight-log v1 bundle recorder (SILS_EMU_FLIGHTLOG)
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/emu_flightlog_vehicle.cpp # vehicle-topic glue; reused unchanged (imu/attitude/posvel always publish — WorkshopControlTask's rate_ref/motor/ctrl_output/ctrl_ref stay absent, no PID-specific assumption)
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/emu_vehicle_glue.cpp  # ApiTask scenario-injection registration; reused unchanged
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/scenario.cpp          # P8: *.scn scripted-input driver
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/uwb_source.cpp        # scenario `uwb`: simulated UWB fixes → sensor_uwb
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/uwb_tag_sim.cpp       # UWB driver stand-in: no module, or simulated distances (scenario `uwb_range`)
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/scenario_inject.cpp   # P8: 14B ControlPacket builder (SSOT)
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/console_feeder.cpp    # P8: scripted console bytes → stdin
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/esp_console_shim.cpp  # Phase 6: CLI console registry (cli_task)
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/emu_realtime.cpp      # P6 stage 1: wall-clock pacing (SILS_EMU_REALTIME)
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/rc_stdin.cpp          # P6 stage 1: live RC-over-stdin (SILS_EMU_RC_STDIN)
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/lockstep_bridge.cpp   # external loop in step with the virtual clock (SILS_EMU_BRIDGE_OUT/IN)
    plant/plant.cpp                                           # MuJoCo physics plant
    rtos/scheduler.cpp
    rtos/esp_timer_shim.cpp
    compat/clock_shim.cpp
    compat/log_shim.cpp
    compat/nvs_shim.cpp
    ${EMU_WIN_COMPAT_SRCS})
  # esp_idf_host + compat FIRST (shim headers win), then EMU_FW_INCS (vehicle
  # component/main/tasks includes, shared with emu_vehicle) PLUS the workshop
  # main dir itself (workshop_api.hpp / ws_internal.hpp — no filename collision
  # with vehicle/main, verified).
  # esp_idf_host ＋ compat を最優先（シムヘッダ優先）、続けて EMU_FW_INCS（vehicle の
  # component/main/tasks include、emu_vehicle と共有）＋ workshop 自身の main
  # ディレクトリ（workshop_api.hpp / ws_internal.hpp — vehicle/main とのファイル名
  # 衝突なしを確認済み）。
  target_include_directories(emu_workshop BEFORE PRIVATE
    ${EMU_HOST} ${SILS_COMPAT} ${CMAKE_CURRENT_SOURCE_DIR}/rtos
    ${CMAKE_CURRENT_SOURCE_DIR}/plant ${CMAKE_CURRENT_SOURCE_DIR}/frames
    ${CMAKE_CURRENT_SOURCE_DIR}/devices ${EMU_FW_INCS} ${WS}/main)
  target_link_libraries(emu_workshop PRIVATE Threads::Threads mujoco uwb_position_solver)
  # Same SNN switch as sf_cores above (these executables compile stock_hooks.cpp themselves).
  # 上の sf_cores と同じ SNN の切り替え（これらは stock_hooks.cpp を自前でコンパイルする）。
  # CONFIG_SF_ENABLE_UWB: the UWB position aiding, also off by default on the vehicle (docs/plans/uwb-positioning.md).
  # CONFIG_SF_ENABLE_UWB: UWB 位置補正。これも実機では既定で無効（docs/plans/uwb-positioning.md）。
  target_compile_definitions(emu_workshop PRIVATE CONFIG_SF_ENABLE_SNN=1 CONFIG_SF_ENABLE_UWB=1)
endif()

# -----------------------------------------------------------------------------
# VL53L3CX offline gen4 probe (Milestone 2 visibility tool). Drives the UNMODIFIED
# ST BareDriver against the chip model (devices/vl53_device.cpp) directly on the
# host — NO FreeRTOS / esp_timer / MuJoCo / scheduler — and prints, per frame, the
# full MultiRangingData AND the decoded histogram_bin_data gen4 consumes. OFF by
# default: a debugging tool, not part of the regression set. Fast to rebuild/run.
# VL53L3CX オフライン gen4 プローブ（M2 可視化ツール）。無改変 ST ドライバをチップモデルに
# 直結（FreeRTOS/MuJoCo/スケジューラ無し）。OFF 既定。高速反復用。
# -----------------------------------------------------------------------------
option(SILS_BUILD_VL53_PROBE "Build the offline VL53L3CX gen4 probe (Milestone 2)" OFF)
if(SILS_BUILD_VL53_PROBE)
  set(VL53_SRC ${CMAKE_CURRENT_SOURCE_DIR}/../../firmware/vehicle/components/sf_hal_vl53l3cx)

  # ST driver core (compiled UNMODIFIED). The firmware's vl53lx_platform.c
  # (FreeRTOS/esp) is deliberately NOT in this list — the probe links its own host
  # platform port instead (so no scheduler/timer deps leak in).
  # ST ドライバコア（無改変）。ファームの vl53lx_platform.c は不使用（プローブが自前 port）。
  file(GLOB VL53_CORE_SRCS ${VL53_SRC}/src/vl53lx/*.c)
  list(APPEND VL53_CORE_SRCS
       ${VL53_SRC}/src/vl53lx_platform_ipp.c
       ${VL53_SRC}/src/vl53lx_outlier_filter.c)

  add_executable(vl53_probe
    smoke/vl53_probe.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/vl53_device.cpp
    ${VL53_CORE_SRCS})
  set_target_properties(vl53_probe PROPERTIES C_STANDARD 11)
  # esp_idf_host (driver/i2c_master.h) + compat (esp_err.h) are header-only here.
  target_include_directories(vl53_probe BEFORE PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/esp_idf_host ${SILS_COMPAT}
    ${CMAKE_CURRENT_SOURCE_DIR}/devices
    ${VL53_SRC}/include
    ${VL53_SRC}/include/vl53lx
    ${VL53_SRC}/src
    ${VL53_SRC}/src/vl53lx)
endif()

# -----------------------------------------------------------------------------
# PMW3901 offline flow probe — drives the chip model (devices/pmw3901_device.cpp)
# directly on the host (no FreeRTOS / MuJoCo) to verify the SPI register protocol,
# the motion-burst framing, and the translational flow round-trip deterministically.
# ON by default: it is fast, self-contained, and part of the regression set.
# PMW3901 オフラインフロー probe — チップモデルを host で直接駆動し、SPI レジスタ規約・
# motion burst・並進フロー round-trip を決定論的に検証。既定 ON（高速・自己完結・再確認試験向き）。
# -----------------------------------------------------------------------------
option(SILS_BUILD_PMW3901_PROBE "Build the offline PMW3901 optical-flow probe" ON)
if(SILS_BUILD_PMW3901_PROBE)
  add_executable(pmw3901_probe
    smoke/pmw3901_probe.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/devices/pmw3901_device.cpp)
  target_include_directories(pmw3901_probe PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/devices)
endif()

# -----------------------------------------------------------------------------
# Python bindings for firmware control laws (P5 stage 1): compile the REAL
# sf::PID struct (firmware/vehicle/components/sf_controller_pid/include/
# pid.hpp, unmodified, header-only, zero #includes) via pybind11 and expose it
# as `stampfly_control.PID`. Purpose: eliminate hand-sync drift between the
# firmware C++ control law and its Python re-implementations (rate_sysid.py's
# replay_pid(), etc.) by calling the real C++ directly instead of trusting a
# second hand-port to stay in sync. See simulator/tests/test_pid_lockstep.py
# for the numerical-equivalence proof this enables, and simulator/sils/
# README.md for usage.
#
# ON by default so `sf sils build` (no target arg) builds it as part of the
# default target set, but the guard below degrades to a WARN+skip (not a hard
# configure failure) when Python3 development headers are unavailable, so a
# dev machine without them can still build every other SILS target.
#
# ファーム制御則の Python バインディング（P5 stage 1）: 本物の sf::PID 構造体
# （pid.hpp、無改変・ヘッダオンリー・#include ゼロ）を pybind11 でコンパイルし
# `stampfly_control.PID` として公開する。目的: ファームの C++ 制御則と Python
# 再実装（rate_sysid.py の replay_pid() 等）の手動同期ドリフトを、本物の C++ を
# 直接呼ぶことで解消する（二重の手動移植が同期し続ける保証に頼らない）。
# 数値等価性の証明は simulator/tests/test_pid_lockstep.py、使い方は
# simulator/sils/README.md 参照。
#
# 既定 ON — `sf sils build`（target 未指定）の既定ビルド対象に含まれる。ただし
# 下記ガードは Python3 開発ヘッダが無い環境では configure を失敗させず
# WARN+スキップに留める（それ以外の SILS ターゲットは開発ヘッダ無しでも
# ビルドできるようにするため）。
# -----------------------------------------------------------------------------
option(SILS_BUILD_PYBIND_CONTROL "Build pybind11 Python bindings for firmware control laws (stampfly_control module)" ON)
if(SILS_BUILD_PYBIND_CONTROL)
  # On macOS, CMake's FindPython3 defaults to searching Apple's Frameworks
  # location BEFORE the PATH-resolved interpreter (Python3_FIND_FRAMEWORK
  # defaults to FIRST) -- this silently picks up an unrelated Homebrew-managed
  # framework Python (observed: 3.14) instead of the ESP-IDF-managed venv
  # python3 that `source setup_env.sh` puts first on PATH (3.12, the one with
  # sfcli/pytest/numpy installed). Setting LAST makes CMake prefer the
  # PATH/venv interpreter, matching the interpreter every other `sf` command
  # runs under.
  # macOS では CMake の FindPython3 が既定で Apple Frameworks 側を PATH 解決の
  # インタプリタより先に探索する（Python3_FIND_FRAMEWORK の既定は FIRST）ため、
  # `source setup_env.sh` が PATH 先頭に置く ESP-IDF 管理の venv python3（3.12、
  # sfcli/pytest/numpy 導入済み）ではなく、無関係な Homebrew 管理の framework
  # Python（実測 3.14）が黙って選ばれる。LAST にして PATH/venv 側の
  # インタプリタを優先させ、他の `sf` コマンドと同じインタプリタに揃える。
  set(Python3_FIND_FRAMEWORK LAST)
  find_package(Python3 COMPONENTS Interpreter Development.Module QUIET)
  if(NOT Python3_FOUND)
    message(WARNING "Python3 development headers not found -- skipping stampfly_control pybind11 module (SILS_BUILD_PYBIND_CONTROL)")
  else()
    include(FetchContent)
    # pybind11 v3.0.4: latest stable tag at the time this was added (checked via
    # `git ls-remote --tags`), pinned exactly (never a moving branch).
    # pybind11 v3.0.4: 追加当時の最新安定タグ（`git ls-remote --tags` で確認）。
    # 常に固定タグを指定し、移動するブランチは使わない。
    FetchContent_Declare(
      pybind11
      GIT_REPOSITORY https://github.com/pybind/pybind11.git
      GIT_TAG v3.0.4
      GIT_SHALLOW TRUE
    )
    FetchContent_MakeAvailable(pybind11)

    pybind11_add_module(stampfly_control pybind/sf_control_bindings.cpp)
    target_include_directories(stampfly_control PRIVATE
      ${VN}/components/sf_controller_pid/include)
  endif()
endif()
