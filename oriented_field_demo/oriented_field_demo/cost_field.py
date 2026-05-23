from dataclasses import dataclass

import numpy as np

from .config import DIR_TO_DELTA, Config


@dataclass
class CostField:
    attribute_cost_map: np.ndarray
    directional_cost_map: np.ndarray
    lethal_map: np.ndarray


def build_anisotropic_cost_field(height_map: np.ndarray, config: Config) -> CostField:
    h, w = height_map.shape
    inf = config.cost.inf
    max_h = max(config.cost.max_crossable_height, 1.0e-9)
    lethal_map = height_map > config.cost.lethal_height_threshold
    attribute_cost_map = config.cost.w_attr * height_map / max_h
    attribute_cost_map = attribute_cost_map.astype(float)
    attribute_cost_map[lethal_map] = config.cost.max_attribute_cost
    directional_cost_map = np.full((h, w, 4), inf, dtype=float)

    for i in range(h):
        for j in range(w):
            if lethal_map[i, j]:
                continue
            for direction, (di, dj) in DIR_TO_DELTA.items():
                ni = i + di
                nj = j + dj
                if ni < 0 or ni >= h or nj < 0 or nj >= w:
                    continue
                if lethal_map[ni, nj]:
                    continue
                dh = abs(float(height_map[ni, nj]) - float(height_map[i, j]))
                directional_cost_map[i, j, direction] = config.cost.w_grad * dh / max_h

    return CostField(attribute_cost_map, directional_cost_map, lethal_map)
