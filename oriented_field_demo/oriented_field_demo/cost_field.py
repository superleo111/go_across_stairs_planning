from dataclasses import dataclass

import numpy as np

from .config import DIR_TO_DELTA, Config


@dataclass
class CostField:
    height_cost_map: np.ndarray
    gradient_x_map: np.ndarray
    gradient_y_map: np.ndarray
    gradient_mag_map: np.ndarray
    slope_cost_map: np.ndarray
    terrain_risk_map: np.ndarray
    lethal_map: np.ndarray

    @property
    def attribute_cost_map(self) -> np.ndarray:
        return self.height_cost_map

    @property
    def directional_cost_map(self) -> np.ndarray:
        h, w = self.height_cost_map.shape
        directional = np.zeros((h, w, 4), dtype=float)
        for direction, (di, dj) in DIR_TO_DELTA.items():
            gx = self.gradient_x_map
            gy = self.gradient_y_map
            directional[:, :, direction] = np.abs(gx * float(dj) + gy * float(di))
        directional[self.lethal_map, :] = np.inf
        return directional


def build_anisotropic_cost_field(height_map: np.ndarray, config: Config) -> CostField:
    max_h = max(config.cost.max_crossable_height, 1.0e-9)
    lethal_map = height_map > config.cost.lethal_height_threshold
    resolution = max(config.map.resolution, 1.0e-9)

    gradient_y_map, gradient_x_map = np.gradient(height_map.astype(float), resolution, resolution)
    gradient_mag_map = np.hypot(gradient_x_map, gradient_y_map)

    height_cost_map = config.cost.w_height * height_map / max_h
    height_cost_map = height_cost_map.astype(float)
    height_cost_map[lethal_map] = config.cost.max_attribute_cost

    slope_cost_map = config.cost.w_slope * gradient_mag_map
    terrain_risk_map = (
        height_cost_map
        + slope_cost_map
        + config.cost.w_grad * gradient_mag_map
    )
    terrain_risk_map = terrain_risk_map.astype(float)
    terrain_risk_map[lethal_map] = config.cost.max_attribute_cost

    return CostField(
        height_cost_map=height_cost_map,
        gradient_x_map=gradient_x_map,
        gradient_y_map=gradient_y_map,
        gradient_mag_map=gradient_mag_map,
        slope_cost_map=slope_cost_map,
        terrain_risk_map=terrain_risk_map,
        lethal_map=lethal_map,
    )
