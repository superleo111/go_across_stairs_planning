import math
import os
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

import numpy as np


Pose = Tuple[float, float, float]
Point = Tuple[float, float]


def _load_minimal_prototype() -> None:
    candidate_dirs = []
    env_dir = os.environ.get("LOW_WALL_NAV_DEMO_DIR")
    if env_dir:
        candidate_dirs.append(Path(env_dir))

    current_file = Path(__file__).resolve()
    candidate_dirs.extend(
        [
            current_file.parents[2] / "low_wall_nav_demo",
            Path.cwd() / "src_mr" / "low_wall_nav_demo",
            Path.cwd() / "src" / "low_wall_nav_demo",
            Path.cwd() / "low_wall_nav_demo",
        ]
    )

    try:
        from ament_index_python.packages import get_package_share_directory

        candidate_dirs.append(
            Path(get_package_share_directory("low_wall_nav2_smac_demo"))
            / "low_wall_nav_demo"
        )
    except Exception:
        pass

    for demo_dir in candidate_dirs:
        if (demo_dir / "config.py").exists():
            demo_path = str(demo_dir)
            if demo_path not in sys.path:
                sys.path.insert(0, demo_path)
            return

    searched = ", ".join(str(path) for path in candidate_dirs)
    raise RuntimeError(f"Cannot find low_wall_nav_demo prototype modules. Searched: {searched}")


_load_minimal_prototype()

from config import create_default_config  # noqa: E402
from crossing_candidates import (  # noqa: E402
    CrossingCandidate,
    build_candidate,
    extract_low_wall_segments,
    filter_candidates_by_geometry,
    sample_crossing_positions,
)
from crossing_planner import build_crossing_path  # noqa: E402
from geometry import CollisionChecker, angle_diff, normalize_angle  # noqa: E402
from lattice_astar import LatticeAStar, plan_to_each_candidate  # noqa: E402
from lattice_primitives import build_motion_primitives  # noqa: E402
from map_builder import build_height_map, build_semantic_layers  # noqa: E402
from post_cross_planner import plan_exit_to_goal  # noqa: E402
from task_analyzer import TaskType, analyze_task  # noqa: E402
from trajectory import assemble_full_trajectory  # noqa: E402


@dataclass
class TimedSegment:
    start_time: float
    end_time: float
    pose_a: Pose
    pose_b: Pose
    v: float
    omega: float
    phase: str

    @property
    def duration(self) -> float:
        return self.end_time - self.start_time


@dataclass
class PlanBundle:
    config: object
    height_map: np.ndarray
    xs: np.ndarray
    ys: np.ndarray
    all_candidates: List[CrossingCandidate]
    best_candidate: Optional[CrossingCandidate]
    full_path: List[Pose]
    labels: List[str]
    timed_segments: List[TimedSegment]
    start_pose: Pose
    goal_point: Point
    planner_name: str
    expanded_states: int
    status_text: str

    @property
    def duration(self) -> float:
        if not self.timed_segments:
            return 0.0
        return self.timed_segments[-1].end_time


def time_parameterize_path(
    path: Sequence[Pose],
    labels: Sequence[str],
    max_linear_speed: float,
    max_angular_speed: float,
) -> List[TimedSegment]:
    if max_linear_speed <= 0.0:
        raise ValueError("max_linear_speed must be positive")
    if max_angular_speed <= 0.0:
        raise ValueError("max_angular_speed must be positive")

    timed: List[TimedSegment] = []
    current_time = 0.0
    for idx in range(len(path) - 1):
        pose_a = path[idx]
        pose_b = path[idx + 1]
        dx = pose_b[0] - pose_a[0]
        dy = pose_b[1] - pose_a[1]
        dxy = math.hypot(dx, dy)
        dtheta = angle_diff(pose_b[2], pose_a[2])
        phase = labels[idx] if idx < len(labels) else "UNKNOWN"

        linear_duration = dxy / max_linear_speed if dxy > 1e-6 else 0.0
        angular_duration = abs(dtheta) / max_angular_speed if abs(dtheta) > 1e-6 else 0.0
        duration = max(linear_duration, angular_duration, 1e-3)

        v = 0.0
        if dxy > 1e-6:
            motion_heading = math.atan2(dy, dx)
            forward_error = abs(angle_diff(motion_heading, pose_a[2]))
            backward_error = abs(angle_diff(motion_heading, pose_a[2] + math.pi))
            direction = 1.0 if forward_error <= backward_error else -1.0
            v = direction * min(max_linear_speed, dxy / duration)

        omega = 0.0
        if abs(dtheta) > 1e-6:
            omega = math.copysign(min(max_angular_speed, abs(dtheta) / duration), dtheta)

        timed.append(
            TimedSegment(
                start_time=current_time,
                end_time=current_time + duration,
                pose_a=pose_a,
                pose_b=pose_b,
                v=v,
                omega=omega,
                phase=phase,
            )
        )
        current_time += duration
    return timed


def sample_timed_segments(segments: Sequence[TimedSegment], t: float) -> Tuple[Pose, float, float, str]:
    if not segments:
        return (0.0, 0.0, 0.0), 0.0, 0.0, "IDLE"

    if t <= 0.0:
        first = segments[0]
        return first.pose_a, first.v, first.omega, first.phase
    if t >= segments[-1].end_time:
        last = segments[-1]
        return last.pose_b, 0.0, 0.0, "DONE"

    for segment in segments:
        if segment.start_time <= t <= segment.end_time:
            duration = max(segment.duration, 1e-9)
            alpha = (t - segment.start_time) / duration
            ax, ay, atheta = segment.pose_a
            bx, by, btheta = segment.pose_b
            pose = (
                ax + alpha * (bx - ax),
                ay + alpha * (by - ay),
                normalize_angle(atheta + alpha * angle_diff(btheta, atheta)),
            )
            return pose, segment.v, segment.omega, segment.phase

    last = segments[-1]
    return last.pose_b, 0.0, 0.0, "DONE"


def build_low_wall_smac_plan(
    start_pose: Pose,
    goal_point: Point,
    resolution: float,
    max_linear_speed: float,
    max_angular_speed: float,
) -> PlanBundle:
    config = create_default_config(start_pose, goal_point, resolution=resolution)
    config.velocity.v_nominal = max_linear_speed
    config.velocity.v_cross = max_linear_speed
    config.velocity.omega_nominal = max_angular_speed

    height_map, xs, ys = build_height_map(config)
    layers = build_semantic_layers(height_map)
    checker = CollisionChecker(xs, ys, layers, config)
    task_type = analyze_task(start_pose, goal_point, config)

    all_candidates: List[CrossingCandidate] = []
    best_candidate: Optional[CrossingCandidate] = None
    expanded_states = 0

    if task_type != TaskType.LOW_WALL_CROSSING_REQUIRED:
        success, path, reason = plan_exit_to_goal(start_pose, goal_point, checker, config)
        if not success:
            raise RuntimeError(f"normal navigation failed: {reason}")
        labels = ["NORMAL"] * len(path)
        timed = time_parameterize_path(path, labels, max_linear_speed, max_angular_speed)
        return PlanBundle(
            config=config,
            height_map=height_map,
            xs=xs,
            ys=ys,
            all_candidates=[],
            best_candidate=None,
            full_path=path,
            labels=labels,
            timed_segments=timed,
            start_pose=start_pose,
            goal_point=goal_point,
            planner_name="nav2_smac_planner/SmacPlannerLattice-compatible",
            expanded_states=0,
            status_text="normal navigation, no low-wall crossing required",
        )

    west_wall = extract_low_wall_segments(config)[0]
    y_samples = sample_crossing_positions(west_wall, config)
    all_candidates = [
        build_candidate(idx, y_cross, west_wall, config)
        for idx, y_cross in enumerate(y_samples)
    ]
    valid_candidates = filter_candidates_by_geometry(
        all_candidates, checker, xs, ys, config
    )

    primitives = build_motion_primitives(config)
    lattice = LatticeAStar(xs, ys, checker, primitives, config)
    success, best_candidate, all_candidates = plan_to_each_candidate(
        lattice, start_pose, valid_candidates, goal_point, config
    )
    expanded_states = sum(candidate.expanded_states for candidate in all_candidates)

    if not success or best_candidate is None:
        raise RuntimeError("no feasible Smac-style lattice alignment path to any crossing candidate")

    success_cross, crossing_path, cross_reason = build_crossing_path(
        best_candidate, checker, config
    )
    if not success_cross:
        raise RuntimeError(f"selected candidate failed crossing validation: {cross_reason}")

    success_post, post_cross_path, post_reason = plan_exit_to_goal(
        best_candidate.P_exit_out, goal_point, checker, config
    )
    if not success_post:
        raise RuntimeError(f"cannot navigate from wall exit to final goal: {post_reason}")

    full_path, labels = assemble_full_trajectory(
        best_candidate.alignment_path,
        crossing_path,
        post_cross_path,
    )
    timed = time_parameterize_path(full_path, labels, max_linear_speed, max_angular_speed)
    status_text = (
        f"selected crossing y={best_candidate.y_cross:.2f} m, "
        f"alignment cost={best_candidate.alignment_cost:.2f}, "
        f"total cost={best_candidate.total_cost:.2f}"
    )

    return PlanBundle(
        config=config,
        height_map=height_map,
        xs=xs,
        ys=ys,
        all_candidates=all_candidates,
        best_candidate=best_candidate,
        full_path=full_path,
        labels=labels,
        timed_segments=timed,
        start_pose=start_pose,
        goal_point=goal_point,
        planner_name="nav2_smac_planner/SmacPlannerLattice-compatible",
        expanded_states=expanded_states,
        status_text=status_text,
    )
