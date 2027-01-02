# Drone show: the show file (read, check, store) and the sequence of one performance.
# ドローンショー: 演技ファイル（読む・検査する・保存する）と、1 回の演技の進行。
#
# include/show_protocol.hpp is a copy of a generated file; do not edit it here (docs/show_flight.md).
# include/show_protocol.hpp は生成物の写し。ここで編集しない（docs/show_flight.md）。
idf_component_register(
    SRCS "show_file.cpp" "show_runner.cpp" "show_storage.cpp"
    INCLUDE_DIRS "include"
    REQUIRES sf_core sf_state esp_partition
)
