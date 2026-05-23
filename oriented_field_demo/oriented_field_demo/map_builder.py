from dataclasses import dataclass

import numpy as np

from .config import Config


@dataclass
class SemanticLayers:
    free: np.ndarray
    low: np.ndarray
    high: np.ndarray


def build_height_map(config: Config):
    res = config.map.resolution
    xs = np.arange(config.map.x_min, config.map.x_max + 0.5 * res, res)
    ys = np.arange(config.map.y_min, config.map.y_max + 0.5 * res, res)
    height_map = np.zeros((len(ys), len(xs)), dtype=float)
    s = config.scene

    for i, y in enumerate(ys):
        for j, x in enumerate(xs):
            height = 0.0
            if -s.west_wall_width <= x <= 0.0 and 0.0 <= y <= s.inner_length_y:
                height = max(height, s.west_wall_height)
            if (
                s.inner_width_x <= x <= s.inner_width_x + s.other_wall_width
                and 0.0 <= y <= s.inner_length_y
            ):
                height = max(height, s.other_wall_height)
            if (
                -s.west_wall_width <= x <= s.inner_width_x + s.other_wall_width
                and -s.other_wall_width <= y <= 0.0
            ):
                height = max(height, s.other_wall_height)
            if (
                -s.west_wall_width <= x <= s.inner_width_x + s.other_wall_width
                and s.inner_length_y <= y <= s.inner_length_y + s.other_wall_width
            ):
                height = max(height, s.other_wall_height)
            height_map[i, j] = height

    return height_map, xs, ys


def build_semantic_layers(height_map: np.ndarray, config: Config) -> SemanticLayers:
    return SemanticLayers(
        free=height_map <= 0.05,
        low=(height_map > 0.05) & (height_map <= config.cost.lethal_height_threshold),
        high=height_map > config.cost.lethal_height_threshold,
    )
