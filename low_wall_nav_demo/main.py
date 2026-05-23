import argparse
import os
from typing import Dict, List

from config import (
    DEFAULT_GOAL_POINT,
    DEFAULT_RESOLUTION,
    DEFAULT_START_POSE,
    Point,
    Pose,
    create_default_config,
)
from crossing_candidates import (
    build_candidate,
    extract_low_wall_segments,
    filter_candidates_by_geometry,
    sample_crossing_positions,
)
from crossing_planner import build_crossing_path
from geometry import CollisionChecker
from lattice_astar import LatticeAStar, plan_to_each_candidate
from lattice_primitives import build_motion_primitives
from map_builder import build_height_map, build_semantic_layers
from post_cross_planner import plan_exit_to_goal
from task_analyzer import TaskType, analyze_task
from trajectory import assemble_full_trajectory, trajectory_to_velocity_commands
from visualizer import plot_static_result


def parse_pose(values: List[float]) -> Pose:
    return (float(values[0]), float(values[1]), float(values[2]))


def parse_point(values: List[float]) -> Point:
    return (float(values[0]), float(values[1]))


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Nav2 Smac-style state lattice prototype for low-wall crossing."
    )
    parser.add_argument(
        "--start",
        type=float,
        nargs=3,
        metavar=("X", "Y", "THETA"),
        default=DEFAULT_START_POSE,
        help="start pose, radians for theta",
    )
    parser.add_argument(
        "--goal",
        type=float,
        nargs=2,
        metavar=("X", "Y"),
        default=DEFAULT_GOAL_POINT,
        help="goal point outside the wall",
    )
    parser.add_argument("--resolution", type=float, default=DEFAULT_RESOLUTION)
    parser.add_argument(
        "--output",
        default=os.path.join(os.path.dirname(__file__), "low_wall_nav_result.png"),
        help="path for the static matplotlib output",
    )
    return parser


def summarize_commands(commands) -> Dict[str, float]:
    duration = sum(cmd.duration for cmd in commands)
    cross_duration = sum(cmd.duration for cmd in commands if cmd.phase == "CROSS")
    return {"duration": duration, "cross_duration": cross_duration}


def main() -> int:
    args = build_arg_parser().parse_args()
    start_pose = parse_pose(args.start)
    goal_point = parse_point(args.goal)
    config = create_default_config(start_pose, goal_point, resolution=args.resolution)

    height_map, xs, ys = build_height_map(config)
    layers = build_semantic_layers(height_map)
    checker = CollisionChecker(xs, ys, layers, config)
    task_type = analyze_task(start_pose, goal_point, config)

    print("Map:")
    print(f"  resolution: {config.map.resolution:.2f} m")
    print(f"  size: {len(xs)} x {len(ys)} cells")
    print("Task:")
    print(f"  task_type: {task_type.value}")
    print(f"  start_pose: {start_pose}")
    print(f"  goal_point: {goal_point}")

    if task_type != TaskType.LOW_WALL_CROSSING_REQUIRED:
        success_post, path, reason = plan_exit_to_goal(start_pose, goal_point, checker, config)
        if not success_post:
            print(f"Normal navigation failed: {reason}")
            return 2
        labels = ["NORMAL"] * len(path)
        commands = trajectory_to_velocity_commands(path, labels, config)
        plot_static_result(
            height_map,
            xs,
            ys,
            [],
            None,
            path,
            [],
            [],
            start_pose,
            goal_point,
            config,
            args.output,
        )
        print(f"Trajectory poses: {len(path)}")
        print(f"Velocity commands: {len(commands)}")
        print(f"Visualization: {args.output}")
        return 0

    west_wall = extract_low_wall_segments(config)[0]
    y_samples = sample_crossing_positions(west_wall, config)
    candidates = [
        build_candidate(idx, y_cross, west_wall, config)
        for idx, y_cross in enumerate(y_samples)
    ]
    valid_candidates = filter_candidates_by_geometry(candidates, checker, xs, ys, config)

    primitives = build_motion_primitives(config)
    lattice = LatticeAStar(xs, ys, checker, primitives, config)
    success, best_candidate, all_results = plan_to_each_candidate(
        lattice, start_pose, valid_candidates, goal_point, config
    )

    print("Candidates:")
    print(f"  total: {len(candidates)}")
    print(f"  geometry-valid: {len(valid_candidates)}")
    print(f"  lattice-success: {sum(1 for c in all_results if c.alignment_path)}")

    if not success or best_candidate is None:
        plot_static_result(
            height_map,
            xs,
            ys,
            candidates,
            None,
            [],
            [],
            [],
            start_pose,
            goal_point,
            config,
            args.output,
        )
        print("No feasible alignment path to any crossing candidate")
        print(f"Visualization: {args.output}")
        return 3

    success_cross, crossing_path, cross_reason = build_crossing_path(
        best_candidate, checker, config
    )
    if not success_cross:
        print(f"Selected candidate failed crossing path validation: {cross_reason}")
        return 4

    success_post, post_cross_path, post_reason = plan_exit_to_goal(
        best_candidate.P_exit_out, goal_point, checker, config
    )
    if not success_post:
        print(f"Cannot navigate from wall exit to final goal: {post_reason}")
        return 5

    full_path, labels = assemble_full_trajectory(
        best_candidate.alignment_path,
        crossing_path,
        post_cross_path,
    )
    commands = trajectory_to_velocity_commands(full_path, labels, config)
    command_summary = summarize_commands(commands)

    plot_static_result(
        height_map,
        xs,
        ys,
        candidates,
        best_candidate,
        best_candidate.alignment_path,
        crossing_path,
        post_cross_path,
        start_pose,
        goal_point,
        config,
        args.output,
    )

    print("Best candidate:")
    print(f"  y_cross: {best_candidate.y_cross:.2f}")
    print(f"  P_align_in: {best_candidate.P_align_in}")
    print(f"  P_cross: {best_candidate.P_cross}")
    print(f"  P_exit_out: {best_candidate.P_exit_out}")
    print(f"  alignment_cost: {best_candidate.alignment_cost:.3f}")
    print(f"  total_cost: {best_candidate.total_cost:.3f}")
    print("A*:")
    print(f"  expanded states: {best_candidate.expanded_states}")
    print(f"  alignment path poses: {len(best_candidate.alignment_path)}")
    print("Trajectory:")
    print(f"  poses: {len(full_path)}")
    print(f"  commands: {len(commands)}")
    print(f"  estimated duration: {command_summary['duration']:.2f} s")
    print(f"  crossing duration: {command_summary['cross_duration']:.2f} s")
    print(f"Visualization: {args.output}")
    print("First velocity commands:")
    for cmd in commands[:10]:
        print(
            f"  phase={cmd.phase:10s} v={cmd.v:+.2f} "
            f"omega={cmd.omega:+.2f} duration={cmd.duration:.2f}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
