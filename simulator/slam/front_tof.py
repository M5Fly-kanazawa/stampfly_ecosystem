"""Model of the forward ToF (VL53L3CX): one distance from a wide cone of light.
前方 ToF（VL53L3CX）のモデル: 広がった光の円すいから 1 つの距離だけを返す。

The sensor does not measure along a line. Light returns from every surface inside a cone of
about 25 degrees, and the driver reports the nearest group of returns. Two effects follow that
matter for mapping, and both come out of the ray bundle below: a wall seen at an angle reads
shorter than its distance on the axis, and at low height the floor enters the cone.
このセンサは線の上を測らない。約 25 度の円すいの中の全ての面から光が戻り、ドライバは最も近い
反射のまとまりを報告する。地図作成に効く 2 つの現象が、下の光線の束から自然に出る: 斜めの壁は
軸上の距離より短く読める。低い高さでは床が円すいに入る。
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .world import World


@dataclass(frozen=True)
class FrontTofConfig:
    # Full field of view of the VL53L3CX (datasheet: 25 deg). / 視野の全角（データシート 25 度）。
    fov_deg: float = 25.0
    # Farthest distance that gives a reading. 1.8 m is what the real craft measured with the
    # default setting (histogram merge off); 3.0 m with merge on, but then readings are about
    # 0.2 s old while moving (firmware/vehicle/docs/detailed_design.md, 2026-11-23).
    # 読みが得られる最も遠い距離。既定の設定（ヒストグラム併合なし）の実機の実測が 1.8 m。併合ありは
    # 3.0 m だが、動いている間の読みは約 0.2 秒古い（detailed_design.md、2026-11-23）。
    max_range: float = 1.8
    min_range: float = 0.04
    delay_s: float = 0.0
    # Noise: standard deviation = base + slope * distance [m] (assumed; the downward sensor
    # measured 2-4 mm below 1.5 m). / 雑音: 標準偏差 = base + slope × 距離（仮定。下向きの実測は 1.5 m 以下で 2〜4 mm）。
    noise_base: float = 0.004
    noise_slope: float = 0.008
    # Probability that a sample is lost although a surface is in range (assumed).
    # 面が範囲内にあるのに標本が欠ける確率（仮定）。
    dropout: float = 0.02
    # Sensor position ahead of the craft's centre [m]. / 機体中心から前方への取り付け位置 [m]。
    mount_forward: float = 0.03


DEFAULT = FrontTofConfig()
LONG_RANGE = FrontTofConfig(max_range=3.0, delay_s=0.2)


class FrontTof:
    """Simulated sensor / 模擬センサ。"""

    RINGS = ((0.0, 1), (0.33, 6), (0.66, 12), (1.0, 18))   # (fraction of the half angle, rays)
    # Returns within this depth of the nearest one form one group. / この奥行き以内の反射を 1 群とする。
    GROUP_DEPTH = 0.12
    # Smallest share of the light a group needs to be detected. / 群の検出に要る光の割合の下限。
    MIN_SHARE = 0.06

    def __init__(self, world: World, config: FrontTofConfig = DEFAULT, seed: int = 1):
        self.world = world
        self.config = config
        self._rng = np.random.default_rng(seed)
        half = math.radians(config.fov_deg / 2)
        rays, weights = [], []
        for fraction, count in self.RINGS:
            angle = half * fraction
            for k in range(count):
                turn = 2 * math.pi * k / count
                rays.append((math.cos(angle), math.sin(angle) * math.cos(turn), math.sin(angle) * math.sin(turn)))
                weights.append(math.exp(-0.5 * (fraction / 0.6) ** 2))
        self._rays = np.array(rays)                       # body axes: forward, right, down
        self._weights = np.array(weights) / np.sum(weights)

    def measure(self, position: np.ndarray, rotation: np.ndarray) -> float | None:
        """One sample from the true pose: position (x, y, height), rotation body FRD -> NED.
        Returns the distance [m], or None when there is no valid reading.
        真の位置（x, y, 高さ）と姿勢（機体 FRD → NED の回転行列）から 1 標本。有効でなければ None。"""
        cfg = self.config
        ned = self._rays @ rotation.T
        up = ned * np.array([1.0, 1.0, -1.0])
        forward = rotation[:, 0] * np.array([1.0, 1.0, -1.0])
        dist, cosine = self.world.raycast(position + forward * cfg.mount_forward, up)
        # Light coming back from a diffuse surface / 拡散面から戻る光の量
        signal = self._weights * cosine / np.maximum(dist, 0.05) ** 2
        for start in np.sort(dist):
            group = (dist >= start) & (dist <= start + self.GROUP_DEPTH)
            if self._weights[group].sum() >= self.MIN_SHARE:
                value = float(np.average(dist[group], weights=signal[group] + 1e-12))
                break
        else:
            return None
        if value > cfg.max_range or value < cfg.min_range or self._rng.random() < cfg.dropout:
            return None
        return value + float(self._rng.normal(0.0, cfg.noise_base + cfg.noise_slope * value))
