from typing import List, Optional, Sequence

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Polygon, Rectangle

from config import Config, Point, Pose
from crossing_candidates import CrossingCandidate
from geometry import pose_to_footprint_polygon


def plot_vehicle_footprint(ax, pose: Pose, config: Config, **kwargs) -> None:
    corners = pose_to_footprint_polygon(pose, config.vehicle)
    poly = Polygon(corners, closed=True, fill=False, **kwargs)
    ax.add_patch(poly)
    x, y, theta = pose
    ax.arrow(
        x,
        y,
        0.25 * np.cos(theta),
        0.25 * np.sin(theta),
        head_width=0.04,
        head_length=0.06,
        length_includes_head=True,
        color=kwargs.get("edgecolor", "black"),
    )


def plot_candidates(
    ax,
    candidates: Sequence[CrossingCandidate],
    best_candidate: Optional[CrossingCandidate],
) -> None:
    for c in candidates:
        color = "tab:blue" if c.status == "VALID" else "0.65"
        alpha = 0.18 if c.status == "VALID" else 0.08
        x0 = min(c.corridor.x_start, c.corridor.x_end)
        width = abs(c.corridor.x_start - c.corridor.x_end)
        rect = Rectangle(
            (x0, c.corridor.y_center - c.corridor.half_width),
            width,
            2.0 * c.corridor.half_width,
            facecolor=color,
            edgecolor="none",
            alpha=alpha,
        )
        ax.add_patch(rect)
        marker = "o" if c.status == "VALID" else "x"
        ax.plot(c.P_align_in[0], c.P_align_in[1], marker=marker, color=color, ms=3)
        ax.plot(c.P_cross[0], c.P_cross[1], marker=marker, color="tab:orange", ms=3)
        ax.plot(c.P_exit_out[0], c.P_exit_out[1], marker=marker, color="tab:green", ms=3)

    if best_candidate is not None:
        c = best_candidate
        ax.plot(c.P_align_in[0], c.P_align_in[1], "*", color="tab:blue", ms=12, label="best align")
        ax.plot(c.P_cross[0], c.P_cross[1], "*", color="tab:orange", ms=12, label="best cross")
        ax.plot(c.P_exit_out[0], c.P_exit_out[1], "*", color="tab:green", ms=12, label="best exit")


def plot_path(
    ax,
    path: Sequence[Pose],
    label: str,
    color: str,
    config: Config,
    footprint_stride: int,
) -> None:
    if not path:
        return
    xs = [p[0] for p in path]
    ys = [p[1] for p in path]
    ax.plot(xs, ys, color=color, lw=2.0, label=label)
    for idx in range(0, len(path), max(1, footprint_stride)):
        plot_vehicle_footprint(ax, path[idx], config, edgecolor=color, linewidth=0.7, alpha=0.55)


def plot_static_result(
    height_map: np.ndarray,
    xs: np.ndarray,
    ys: np.ndarray,
    candidates: Sequence[CrossingCandidate],
    best_candidate: Optional[CrossingCandidate],
    alignment_path: Sequence[Pose],
    crossing_path: Sequence[Pose],
    post_cross_path: Sequence[Pose],
    start_pose: Pose,
    goal_point: Point,
    config: Config,
    output_path: str,
) -> None:
    fig, ax = plt.subplots(figsize=(9, 9))

    display = np.zeros_like(height_map)
    display[height_map > 0.20] = 2.0
    display[(height_map > 0.05) & (height_map <= 0.20)] = 1.0
    cmap = matplotlib.colors.ListedColormap(["white", "#f5a623", "#303030"])
    ax.imshow(
        display,
        origin="lower",
        extent=(float(xs[0]), float(xs[-1]), float(ys[0]), float(ys[-1])),
        cmap=cmap,
        interpolation="nearest",
        alpha=0.95,
    )

    plot_candidates(ax, candidates, best_candidate)
    plot_path(ax, alignment_path, "alignment", "tab:blue", config, max(8, len(alignment_path) // 8 or 1))
    plot_path(ax, crossing_path, "crossing", "tab:orange", config, 3)
    plot_path(ax, post_cross_path, "post-cross", "tab:green", config, 5)
    plot_vehicle_footprint(ax, start_pose, config, edgecolor="black", linewidth=1.4)
    ax.plot(start_pose[0], start_pose[1], "ko", ms=5, label="start")
    ax.plot(goal_point[0], goal_point[1], "r*", ms=12, label="goal")

    ax.set_aspect("equal", adjustable="box")
    ax.set_xlim(float(xs[0]), float(xs[-1]))
    ax.set_ylim(float(ys[0]), float(ys[-1]))
    ax.set_xlabel("x East [m]")
    ax.set_ylabel("y North [m]")
    ax.grid(True, color="0.85", linewidth=0.5)
    ax.legend(loc="upper right", fontsize=8)
    ax.set_title("Low-wall crossing navigation prototype")
    fig.tight_layout()
    fig.savefig(output_path, dpi=180)
    plt.close(fig)

