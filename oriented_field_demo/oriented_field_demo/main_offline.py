import argparse
import os

import numpy as np

from .config import (
    DEFAULT_GOAL_POINT,
    DEFAULT_RESOLUTION,
    DEFAULT_START_POSE,
    DIR_TO_THETA,
    NORTH,
    Point,
    Pose,
    create_default_config,
)
from .cost_field import build_anisotropic_cost_field
from .map_builder import build_height_map
from .planner import plan


def parse_pose(values) -> Pose:
    direction = int(round(float(values[2]))) % 4
    return (float(values[0]), float(values[1]), DIR_TO_THETA[direction])


def parse_point(values) -> Point:
    return (float(values[0]), float(values[1]))


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="16-heading Hybrid-A* Lite anisotropic terrain-cost demo."
    )
    parser.add_argument(
        "--start",
        type=float,
        nargs=3,
        default=(DEFAULT_START_POSE[0], DEFAULT_START_POSE[1], NORTH),
        metavar=("X", "Y", "DIR"),
        help="start pose with DIR: 0=EAST, 1=NORTH, 2=WEST, 3=SOUTH",
    )
    parser.add_argument(
        "--goal",
        type=float,
        nargs=2,
        default=DEFAULT_GOAL_POINT,
        metavar=("X", "Y"),
        help="goal point",
    )
    parser.add_argument("--resolution", type=float, default=DEFAULT_RESOLUTION)
    parser.add_argument(
        "--output",
        default=os.path.join(os.path.dirname(__file__), "oriented_field_result.png"),
        help="optional matplotlib summary image",
    )
    parser.add_argument("--no-plot", action="store_true", help="skip matplotlib output")
    return parser


def maybe_plot(height_map, xs, ys, cost_field, result, start_pose, goal_point, output):
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not available; skipped plot")
        return

    fig, axes = plt.subplots(2, 3, figsize=(13, 8), constrained_layout=True)
    extent = [float(xs[0]), float(xs[-1]), float(ys[0]), float(ys[-1])]
    axes[0, 0].imshow(height_map, origin="lower", extent=extent)
    axes[0, 0].set_title("height_map")
    axes[0, 1].imshow(cost_field.height_cost_map, origin="lower", extent=extent)
    axes[0, 1].set_title("height_cost")
    axes[0, 2].imshow(cost_field.slope_cost_map, origin="lower", extent=extent)
    axes[0, 2].set_title("slope_cost")
    axes[1, 0].imshow(cost_field.terrain_risk_map, origin="lower", extent=extent)
    axes[1, 0].set_title("terrain_risk")
    axes[1, 1].imshow(result.visited_heatmap, origin="lower", extent=extent)
    axes[1, 1].set_title("visited")

    ax = axes[1, 2]
    ax.imshow(height_map, origin="lower", extent=extent)
    if result.path:
        ax.plot([p[0] for p in result.path], [p[1] for p in result.path], "w-", linewidth=2)
    ax.plot(start_pose[0], start_pose[1], "go")
    ax.plot(goal_point[0], goal_point[1], "rx")
    ax.set_title("path")
    for item in axes.flat:
        item.set_aspect("equal", adjustable="box")
    fig.savefig(output, dpi=160)
    plt.close(fig)
    print(f"Visualization: {output}")


def main() -> int:
    args = build_arg_parser().parse_args()
    start_pose = parse_pose(args.start)
    goal_point = parse_point(args.goal)
    config = create_default_config(start_pose, goal_point, args.resolution)
    height_map, xs, ys = build_height_map(config)
    cost_field = build_anisotropic_cost_field(height_map, config)
    result = plan(height_map, xs, ys, start_pose, goal_point, config)

    print("Map:")
    print(f"  resolution: {config.map.resolution:.2f} m")
    print(f"  size: {len(xs)} x {len(ys)} cells")
    print(f"  west wall width: {config.scene.west_wall_width:.2f} m")
    print("Cost field:")
    print(f"  height cost shape: {cost_field.height_cost_map.shape}")
    print(f"  gradient shape: {cost_field.gradient_mag_map.shape}")
    print(f"  terrain risk shape: {cost_field.terrain_risk_map.shape}")
    print(f"  lethal cells: {int(np.count_nonzero(cost_field.lethal_map))}")
    print("Planning:")
    print(f"  success: {result.success}")
    print(f"  reason: {result.reason or 'ok'}")
    print(f"  path poses: {len(result.path)}")
    print(f"  final cost: {result.final_cost:.3f}")
    print(f"  expanded states: {result.expanded_states}")

    if not args.no_plot:
        maybe_plot(height_map, xs, ys, cost_field, result, start_pose, goal_point, args.output)

    return 0 if result.success else 2


if __name__ == "__main__":
    raise SystemExit(main())
