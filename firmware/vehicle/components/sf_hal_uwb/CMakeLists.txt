# UWB ranging tag (M5Stamp UWB Module, QM33120W) — optional, build option CONFIG_SF_ENABLE_UWB (default off).
# UWB 測距のタグ（M5Stamp UWB Module、QM33120W）— 任意。ビルドの選択肢 CONFIG_SF_ENABLE_UWB（既定は無効）。
#
# With the option off the component has no sources, so the default firmware image does not change.
# 選択肢が無効のときはソースが無いので、既定のファームのイメージは変わらない。
#
# @design hardware_init.md §6 — HAL connection rules                     [OK]
# @design docs/plans/uwb-positioning.md — §2                             [OK]

set(LOCALIZER vendor/m5stamp_uwb_localizer)
set(UWB_SRCS "")
set(UWB_PRIV_INCLUDES "")
if(CONFIG_SF_ENABLE_UWB)
    set(UWB_SRCS
        uwb_tag_wrapper.cpp
        uwb_position_solver.cpp
        ${LOCALIZER}/qm33120w_sdk/deca_compat.c
        ${LOCALIZER}/qm33120w_sdk/deca_interface.c
        ${LOCALIZER}/qm33120w_sdk/deca_rsl.c
        ${LOCALIZER}/qm33120w_sdk/dw3720/dw3720_device.c
        ${LOCALIZER}/qm33120w_sdk/lib/qmath/src/qmath.c
        ${LOCALIZER}/uwb_port/src/uwb_port.c
        ${LOCALIZER}/uwb_qm33120/src/uwb_qm33120.cpp
        ${LOCALIZER}/uwb_qm33120/src/uwb_qm33120_twr.cpp
        ${LOCALIZER}/uwb_qm33120/src/uwb_qm33120_phy_kconfig.cpp
        ${LOCALIZER}/uwb_loc/src/uwb_model.c
        ${LOCALIZER}/uwb_loc/src/uwb_closed_form.c
        ${LOCALIZER}/uwb_loc/src/uwb_nls.c
        ${LOCALIZER}/uwb_loc/src/uwb_ekf.c
        ${LOCALIZER}/uwb_math/src/uwb_math.c
        ${LOCALIZER}/uwb_ranging/src/uwb_ranging_anchor_table.cpp
        ${LOCALIZER}/uwb_ranging/src/uwb_ranging_mode.cpp
        ${LOCALIZER}/uwb_ranging/src/uwb_ranging_pipeline.cpp
        ${LOCALIZER}/uwb_ranging/src/uwb_ranging_scheduler.cpp)
    set(UWB_PRIV_INCLUDES
        ${LOCALIZER}/qm33120w_sdk
        ${LOCALIZER}/qm33120w_sdk/dw3720
        ${LOCALIZER}/uwb_port/include
        ${LOCALIZER}/uwb_qm33120/include
        ${LOCALIZER}/uwb_loc/include
        ${LOCALIZER}/uwb_loc/src
        ${LOCALIZER}/uwb_math/include
        ${LOCALIZER}/uwb_ranging/include)
endif()

idf_component_register(
    SRCS ${UWB_SRCS}
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS ${UWB_PRIV_INCLUDES}
    REQUIRES driver esp_timer esp_driver_usb_serial_jtag esp_rom heap log
)

if(CONFIG_SF_ENABLE_UWB)
    # UWB_PORT_SPI_SCRATCH_SIZE: two DMA buffers of this size are allocated. The upstream 4096 B is for
    # reading diagnostic memory; ranging moves at most a 127-byte frame and its header at a time.
    # UWB_PORT_SPI_SCRATCH_SIZE: この大きさの DMA バッファを 2 本確保する。取り込み元の 4096 B は診断用の
    # メモリを読むための大きさで、測距で一度に送るのは最大でも 127 バイトのフレームとヘッダだけである。
    target_compile_definitions(${COMPONENT_LIB} PRIVATE
        UWB_PORT_SPI_SCRATCH_SIZE=512
        UWB_MAX_ANCHORS=${CONFIG_UWB_LOC_MAX_ANCHORS}
        UWB_MAX_MEAS=${CONFIG_UWB_LOC_MAX_MEAS}
        UWB_ID_LEN=${CONFIG_UWB_LOC_ID_LEN})
    if(CONFIG_UWB_LOC_USE_FLOAT)
        target_compile_definitions(${COMPONENT_LIB} PRIVATE UWB_USE_FLOAT=1)
    endif()
endif()
