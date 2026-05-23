import math
from dataclasses import dataclass
from typing import List, Sequence, Tuple

from config import Config, Pose
from geometry import angle_diff


@dataclass
class VelocityCommand:
    v: float
    omega: float
    duration: float
    phase: str


def _append_segment(
    full_path: List[Pose],
    labels: List[str],
    segment: Sequence[Pose],
    label: str,
) -> None:
    for pose in segment:
        if full_path and math.hypot(full_path[-1][0] - pose[0], full_path[-1][1] - pose[1]) < 1e-9 and abs(angle_diff(full_path[-1][2], pose[2])) < 1e-9:
            continue
        full_path.append(pose)
        labels.append(label)


def assemble_full_trajectory(
    alignment_path: Sequence[Pose],
    crossing_path: Sequence[Pose],
    post_cross_path: Sequence[Pose],
) -> Tuple[List[Pose], List[str]]:
    full_path: List[Pose] = []
    labels: List[str] = []
    _append_segment(full_path, labels, alignment_path, "ALIGN")
    _append_segment(full_path, labels, crossing_path, "CROSS")
    _append_segment(full_path, labels, post_cross_path, "POST_CROSS")
    return full_path, labels


def trajectory_to_velocity_commands(
    full_path: Sequence[Pose], labels: Sequence[str], config: Config
) -> List[VelocityCommand]:
    commands: List[VelocityCommand] = []
    for idx in range(len(full_path) - 1):
        pose_a = full_path[idx]
        pose_b = full_path[idx + 1]
        phase = labels[idx]
        dx = pose_b[0] - pose_a[0]
        dy = pose_b[1] - pose_a[1]
        dxy = math.hypot(dx, dy)
        dtheta = angle_diff(pose_b[2], pose_a[2])

        if dxy < 1e-4 and abs(dtheta) > 1e-4:
            omega = math.copysign(config.velocity.omega_nominal, dtheta)
            commands.append(
                VelocityCommand(
                    v=0.0,
                    omega=omega,
                    duration=abs(dtheta) / config.velocity.omega_nominal,
                    phase=phase,
                )
            )
            continue

        if dxy >= 1e-4:
            motion_heading = math.atan2(dy, dx)
            forward_error = abs(angle_diff(motion_heading, pose_a[2]))
            backward_error = abs(angle_diff(motion_heading, pose_a[2] + math.pi))
            v_abs = config.velocity.v_cross if phase == "CROSS" else config.velocity.v_nominal
            v = v_abs if forward_error <= backward_error else -v_abs
            commands.append(
                VelocityCommand(v=v, omega=0.0, duration=dxy / v_abs, phase=phase)
            )

    return commands

