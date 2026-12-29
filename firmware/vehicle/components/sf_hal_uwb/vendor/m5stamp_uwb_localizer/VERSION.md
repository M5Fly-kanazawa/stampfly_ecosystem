# m5stamp_uwb_localizer — vendored subset

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。

## 1. 出典と版

| 項目 | 内容 |
|---|---|
| 出典 | [kouhei1970/m5stamp_uwb_localizer](https://github.com/kouhei1970/m5stamp_uwb_localizer) の `components/` |
| コミット | `8b33b3a333b16a22c0e8c20b703b9a742cb8be53`（2026-12-13） |
| 使う側 | `firmware/vehicle/components/sf_hal_uwb/uwb_tag_wrapper.cpp` だけ |

### ライセンス

| ディレクトリ | ライセンス | 全文 |
|---|---|---|
| `qm33120w_sdk/` | LicenseRef-QORVO-2（**Qorvo 製の IC と共に使う場合に限り利用できる**） | `qm33120w_sdk/LICENSES/LicenseRef-QORVO-2.txt` |
| `uwb_qm33120/` | MIT（M5Stack Technology CO LTD、Kouhei Ito） | `THIRD_PARTY_LICENSES.md` |
| それ以外 | MIT（Kouhei Ito） | `LICENSE` |

### 取り込んだ範囲と変更点

タグ（測距を始める側）に要るファイルだけを取り込んだ。アンカーの応答側（`uwb_qm33120_responder`）、測距サービス（`uwb_ranging_service`）、USB コンソールの保護（`uwb_port_console_guard`）、ネットワークと設定の保存は入れていない。各コンポーネントの `CMakeLists.txt` の代わりに `sf_hal_uwb/CMakeLists.txt` がビルドする。

| ファイル | 変更 |
|---|---|
| `uwb_port/src/uwb_port.c` | `UWB_PORT_SPI_SCRATCH_SIZE` の定義を `#ifndef` で囲み、ビルド側から大きさを決められるようにした（機体では 512 バイト。空き RAM を節約する） |

他のファイルは無変更。更新するときは、同じ範囲をコピーし直し、上の変更を当て、この文書のコミットを書き換える。

---

<a id="english"></a>

## 1. Source and Version

| Item | Content |
|---|---|
| Source | `components/` of [kouhei1970/m5stamp_uwb_localizer](https://github.com/kouhei1970/m5stamp_uwb_localizer) |
| Commit | `8b33b3a333b16a22c0e8c20b703b9a742cb8be53` (2026-12-13) |
| Used by | only `firmware/vehicle/components/sf_hal_uwb/uwb_tag_wrapper.cpp` |

### Licenses

| Directory | License | Full text |
|---|---|---|
| `qm33120w_sdk/` | LicenseRef-QORVO-2 (**may be used only with an IC made by Qorvo**) | `qm33120w_sdk/LICENSES/LicenseRef-QORVO-2.txt` |
| `uwb_qm33120/` | MIT (M5Stack Technology CO LTD, Kouhei Ito) | `THIRD_PARTY_LICENSES.md` |
| the rest | MIT (Kouhei Ito) | `LICENSE` |

### What Was Taken and Changed

Only the files a tag (the side that starts the ranging) needs were taken. The anchor's responder (`uwb_qm33120_responder`), the ranging service (`uwb_ranging_service`), the USB console guard (`uwb_port_console_guard`), networking and settings storage are left out. `sf_hal_uwb/CMakeLists.txt` builds the sources in place of the components' own `CMakeLists.txt`.

| File | Change |
|---|---|
| `uwb_port/src/uwb_port.c` | The definition of `UWB_PORT_SPI_SCRATCH_SIZE` is wrapped in `#ifndef`, so that the build can set it (512 bytes on the vehicle, to save free RAM) |

All other files are unchanged. To update, copy the same files again, apply the change above and rewrite the commit in this document.
