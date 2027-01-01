# 06_read_baro — 気圧センサで高度を表示する

> **前提:** `sf` コマンドを使います。まだなら、先に[開発環境を入れて](../../../../docs/setup/README.md)ください。新しい端末では、最初に `source setup_env.sh`（Windows は `setup_env.bat`）を実行します。

## 目的

BMP280気圧センサからデータを取得し、気圧から高度を計算する方法を学びます。

## 必要な知識

- I2C通信の基本
- 気圧と高度の関係（国際標準大気）

## ハードウェア

| 部品 | 説明 |
|------|------|
| StampFly | BMP280 気圧センサ (I2C, addr=0x76) |

| 信号 | GPIO |
|------|------|
| SDA | 3 |
| SCL | 4 |

## 実行手順

```bash
source setup_env.sh                                 # Windows: setup_env.bat
sf build vehicle/examples/06_read_baro
sf flash vehicle/examples/06_read_baro -m            # 書き込み後にモニタを開く。終了は Ctrl+]
```

`idf.py` を直接使う場合は例題ディレクトリで `idf.py build flash monitor`
（チップは `sdkconfig.defaults` で ESP32-S3 に固定済み）。

## 動作

気圧（hPa）、温度（C）、推定高度（m）を5Hzでシリアルコンソールに表示します。

## 学べること

- BMP280 HALドライバの使い方
- 気圧→高度の変換公式
- センサのオーバーサンプリング設定
- 温度補償の役割
