# StampFly 飛行安全ガイド

> **Note:** [English version follows after the Japanese section.](#english) / 日本語の後に英語版があります。
>
> **前提:** `sf` コマンドを使います。まだなら、先に[開発環境を入れて](../setup/README.md)ください。新しい端末では、最初に `source setup_env.sh`（Windows は `setup_env.bat`）を実行します。

## 1. 安全の基本原則

### 絶対に守ること

| ルール | 理由 |
|--------|------|
| プロペラガードの損傷がないか確認 | 手指の怪我防止（StampFly は一体型ガード標準搭載） |
| 飛行エリアを確保（2m x 2m 以上） | 衝突回避 |
| 電池が少ない合図（水色の点滅）が出たら着陸する | 電圧が足りなくなり、落ちるおそれがある |
| 周りに人がいないことを確かめ、機体から離れてから離陸する | スティックの押し込みだけで離陸するモードがある |
| 緊急停止方法を事前に確認 | 即座に停止できるように |
| 長い髪はまとめる | プロペラへの巻き込み防止 |

### 緊急停止の方法

送信機で飛ばしているときは、送信機で止めます。スロットル側のスティック（Mode 2 では左、Mode 3 では右）を押し込みます。

| 飛行モード | 1 回押し込む | もう 1 回押し込む |
|---|---|---|
| POS HOLD、ALT HOLD | 自動で着陸する | 着陸の途中なら、その場でモータが止まり、落ちる |
| STABILIZE、ACRO | その場でモータが止まり、落ちる | （モータが回り始めるので、押さない） |

PC から飛ばしているときは、次のどちらかでモータを止めます。送信機も手元に置き、いつでも止められるようにしておきます。

```bash
sf emergency
```

```python
drone.emergency()
```

## 2. 飛行前チェックリスト

飛行前に以下を確認してください：

| # | 確認項目 | チェック |
|---|---------|---------|
| 1 | プロペラガードに破損・変形がない | [ ] |
| 2 | プロペラに損傷がない | [ ] |
| 3 | 電池が十分に充電されている（3.7 V 以上） | [ ] |
| 4 | 飛行エリアが確保されている（障害物なし） | [ ] |
| 5 | 周囲に人がいないことを確認 | [ ] |
| 6 | 送信機の電源が入り、機体とつながっている（PC から飛ばすときは、WiFi もつながっている） | [ ] |
| 7 | 緊急停止方法を確認した | [ ] |

## 3. 飛行中の注意事項

### 室内飛行

- エアコンの風に注意（外乱になる）
- 天井までの距離を確認
- 機体の真上に顔を出さない

### 屋外飛行

- 風速 3m/s 以下で飛行
- 直射日光を避ける（バッテリー温度上昇）
- 飛行エリアを明確に区切る

## 4. バッテリー管理

| 状態 | 電圧 | 対応 |
|------|------|------|
| 満充電 | 4.2 V | 飛行可能 |
| 通常 | 3.7 V 以上 | 飛行可能 |
| 残り少ない | 3.4〜3.7 V | 長く飛ばさず、早めに着陸する |
| 警告 | 3.4 V 以下 | 機体のランプが水色に点滅する。すぐに着陸する |
| 離陸できない | 3.3 V 未満 | 充電する |
| 自動着陸 | 3.0 V | 機体が自動で着陸に入る |

### 充電時の注意

- 専用充電器を使う。StampFly の電池は、[送信機で充電できる](first-flight.md#charge)
- 充電中は目を離さない
- 高温・直射日光を避ける

## 5. 事故発生時の対応

1. **すぐにモータを止める**（1 章「緊急停止の方法」）
2. バッテリーを外す
3. 怪我の有無を確認
4. 教員に報告

---

<a id="english"></a>

## 1. Fundamental Safety Principles

> **Before you start:** This page uses the `sf` command. If you have not done so yet, [install the development environment](../setup/README.md#english) first. In every new terminal, run `source setup_env.sh` (Windows: `setup_env.bat`).

### Mandatory Rules

| Rule | Reason |
|------|--------|
| Check propeller guards for damage | Prevent finger injuries (StampFly has built-in guards) |
| Ensure flight area (2m x 2m minimum) | Collision avoidance |
| Land when the low-battery sign appears (light-blue blinking) | The voltage can become too low and the drone can fall |
| Step back and make sure nobody is near before take-off | In some modes, pressing a stick in is enough to take off |
| Confirm emergency stop method beforehand | Immediate stop capability |
| Tie back long hair | Prevent propeller entanglement |

### Emergency Stop

When you fly with the transmitter, stop with the transmitter: press in the throttle stick (left in Mode 2, right in Mode 3).

| Flight mode | First press | Second press |
|---|---|---|
| POS HOLD, ALT HOLD | The drone lands by itself | During the landing, the motors stop at once and the drone falls |
| STABILIZE, ACRO | The motors stop at once and the drone falls | (Do not press: the motors start again) |

When you fly from a PC, stop the motors with one of these. Keep the transmitter at hand so that you can stop the drone at any time.

```bash
sf emergency
```

```python
drone.emergency()
```

## 2. Pre-Flight Checklist

| # | Check Item | Done |
|---|-----------|------|
| 1 | Propeller guards undamaged | [ ] |
| 2 | No propeller damage | [ ] |
| 3 | Battery sufficiently charged (3.7 V or more) | [ ] |
| 4 | Flight area clear (no obstacles) | [ ] |
| 5 | No people in flight area | [ ] |
| 6 | The transmitter is on and connected to the drone (and the WiFi too, when flying from a PC) | [ ] |
| 7 | Emergency stop method confirmed | [ ] |

## 3. In-Flight Precautions

### Indoor Flight

- Beware of air conditioning (acts as disturbance)
- Check ceiling clearance
- Never place face directly above the drone

### Outdoor Flight

- Fly only in winds below 3 m/s
- Avoid direct sunlight (battery temperature rise)
- Clearly mark the flight area

## 4. Battery Management

| State | Voltage | Action |
|-------|---------|--------|
| Full | 4.2 V | Ready to fly |
| Normal | 3.7 V or more | Ready to fly |
| Getting low | 3.4-3.7 V | Keep the flight short and land early |
| Warning | 3.4 V or less | The drone's lamp blinks light blue. Land at once |
| No take-off | Below 3.3 V | Charge the battery |
| Automatic landing | 3.0 V | The drone starts landing by itself |

### Charging

- Use a charger made for the battery. The [transmitter can charge](first-flight.md#charge-en) the StampFly battery
- Keep an eye on the battery while it charges
- Avoid high temperature and direct sunlight

## 5. Accident Response

1. **Stop the motors at once** ("Emergency Stop" in chapter 1)
2. Disconnect battery
3. Check for injuries
4. Report to instructor
