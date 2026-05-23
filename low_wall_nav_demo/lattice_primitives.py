from dataclasses import dataclass
from math import pi
from typing import List, Optional

from config import Config


@dataclass(frozen=True)
class MotionPrimitive:
    name: str
    motion_type: str
    delta_theta_bin: int
    step_distance: float
    cost: float
    direction: Optional[str]


def build_motion_primitives(config: Config) -> List[MotionPrimitive]:
    primitives: List[MotionPrimitive] = []
    dtheta = 2.0 * pi / config.planner.num_theta_bins
    if config.planner.allow_in_place_rotation:
        primitives.extend(
            [
                MotionPrimitive(
                    name="ROTATE_LEFT",
                    motion_type="ROTATE",
                    delta_theta_bin=1,
                    step_distance=0.0,
                    cost=config.cost.rotation_cost_multiplier * dtheta,
                    direction=None,
                ),
                MotionPrimitive(
                    name="ROTATE_RIGHT",
                    motion_type="ROTATE",
                    delta_theta_bin=-1,
                    step_distance=0.0,
                    cost=config.cost.rotation_cost_multiplier * dtheta,
                    direction=None,
                ),
            ]
        )

    primitives.append(
        MotionPrimitive(
            name="FORWARD",
            motion_type="TRANSLATE",
            delta_theta_bin=0,
            step_distance=config.planner.step_xy,
            cost=config.cost.forward_cost * config.planner.step_xy,
            direction="FORWARD",
        )
    )

    if config.planner.allow_reverse:
        primitives.append(
            MotionPrimitive(
                name="BACKWARD",
                motion_type="TRANSLATE",
                delta_theta_bin=0,
                step_distance=-config.planner.step_xy,
                cost=config.cost.reverse_cost_multiplier * config.planner.step_xy,
                direction="BACKWARD",
            )
        )
    return primitives

