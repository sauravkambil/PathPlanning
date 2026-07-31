import argparse
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.colors import LogNorm
import numpy as np

from visualizer import parse_mapfile


def parse_arguments():
    parser = argparse.ArgumentParser(
        description="Visualize states expanded by the planner at time zero."
    )
    parser.add_argument("map_file", type=Path)
    parser.add_argument(
        "capture_file",
        nargs="?",
        type=Path,
        help="CSV capture; defaults to output/explored_states_<map>_t0.csv",
    )
    parser.add_argument(
        "--animate",
        action="store_true",
        help="Animate a sampled sequence of expanded states.",
    )
    parser.add_argument(
        "--max-animation-points",
        type=int,
        default=50000,
        help="Maximum points shown in the animation.",
    )
    parser.add_argument(
        "--phase",
        choices=("all", "bfs", "space-time"),
        default="all",
        help="Choose which search phase to display.",
    )
    return parser.parse_args()


def load_capture(path):
    capture = np.genfromtxt(path, delimiter=",", names=True, dtype=np.int64)
    capture = np.atleast_1d(capture)
    if capture.size == 0:
        raise ValueError(f"Exploration capture contains no expanded states: {path}")
    return capture


def build_spatial_arrays(capture, x_size, y_size):
    visit_count = np.zeros((y_size, x_size), dtype=np.int64)
    first_expansion = np.full((y_size, x_size), np.nan)

    for record in capture:
        x_index = int(record["x"]) - 1
        y_index = int(record["y"]) - 1
        visit_count[y_index, x_index] += 1
        if np.isnan(first_expansion[y_index, x_index]):
            first_expansion[y_index, x_index] = record["expansion_order"]

    return visit_count, first_expansion


def draw_map(ax, costmap, x_size, y_size):
    ax.imshow(
        costmap,
        cmap="gray_r",
        origin="upper",
        extent=(1, x_size, y_size, 1),
    )
    ax.set_xlim(1, x_size)
    ax.set_ylim(y_size, 1)
    ax.set_aspect("equal")
    ax.set_xlabel("x")
    ax.set_ylabel("y")


def add_problem_overlay(ax, robot_x, robot_y, target_trajectory):
    target_x = [point["x"] for point in target_trajectory]
    target_y = [point["y"] for point in target_trajectory]
    ax.plot(target_x, target_y, color="cyan", linewidth=1, label="target trajectory")
    ax.scatter([robot_x], [robot_y], color="lime", edgecolors="black", s=45, label="start")
    ax.legend(loc="upper right")


def show_static_plots(
    capture,
    costmap,
    x_size,
    y_size,
    robot_x,
    robot_y,
    target_trajectory,
):
    visit_count, first_expansion = build_spatial_arrays(capture, x_size, y_size)
    extent = (1, x_size, y_size, 1)

    figure, axes = plt.subplots(1, 3, figsize=(18, 6))

    draw_map(axes[0], costmap, x_size, y_size)
    visits = np.ma.masked_equal(visit_count, 0)
    visit_image = axes[0].imshow(
        visits,
        cmap="inferno",
        norm=LogNorm(vmin=1, vmax=max(2, int(visit_count.max()))),
        origin="upper",
        extent=extent,
        alpha=0.8,
    )
    add_problem_overlay(axes[0], robot_x, robot_y, target_trajectory)
    axes[0].set_title("Expansion count per map cell")
    figure.colorbar(visit_image, ax=axes[0], label="expanded time-states")

    draw_map(axes[1], costmap, x_size, y_size)
    first_image = axes[1].imshow(
        np.ma.masked_invalid(first_expansion),
        cmap="viridis",
        origin="upper",
        extent=extent,
        alpha=0.85,
    )
    add_problem_overlay(axes[1], robot_x, robot_y, target_trajectory)
    axes[1].set_title("First expansion order")
    figure.colorbar(first_image, ax=axes[1], label="expansion order")

    state_times = capture["time"]
    bins = np.arange(state_times.min(), state_times.max() + 2) - 0.5
    axes[2].hist(state_times, bins=bins, color="steelblue")
    axes[2].set_title("Expanded states by state time")
    axes[2].set_xlabel("absolute state time")
    axes[2].set_ylabel("expanded states")
    axes[2].grid(axis="y", alpha=0.25)

    figure.tight_layout()


def show_animation(capture, costmap, x_size, y_size, max_points):
    sample_step = max(1, len(capture) // max_points)
    sampled = capture[::sample_step]

    figure, axis = plt.subplots(figsize=(8, 8))
    draw_map(axis, costmap, x_size, y_size)
    points = axis.scatter(
        [],
        [],
        c=[],
        cmap="viridis",
        vmin=0,
        vmax=max(1, len(capture) - 1),
        s=3,
    )
    axis.set_title("Expansion order")

    frame_count = min(100, len(sampled))

    def update(frame):
        end = max(1, (frame + 1) * len(sampled) // frame_count)
        visible = sampled[:end]
        points.set_offsets(np.column_stack((visible["x"], visible["y"])))
        points.set_array(visible["expansion_order"])
        axis.set_title(
            f"Expansion order: {int(visible['expansion_order'][-1]) + 1:,}"
            f" / {len(capture):,}"
        )
        return (points,)

    animation = FuncAnimation(
        figure,
        update,
        frames=frame_count,
        interval=60,
        repeat=False,
        blit=False,
    )
    return animation


def main():
    arguments = parse_arguments()
    project_directory = Path(__file__).resolve().parents[1]
    capture_path = arguments.capture_file
    if capture_path is None:
        capture_path = (
            project_directory
            / "output"
            / f"explored_states_{arguments.map_file.stem}_t0.csv"
        )

    (
        x_size,
        y_size,
        _,
        robot_x,
        robot_y,
        target_trajectory,
        costmap,
    ) = parse_mapfile(arguments.map_file)
    capture = load_capture(capture_path)
    if arguments.phase != "all":
        if "search_phase" not in capture.dtype.names:
            raise ValueError("This capture does not contain search phase data.")
        phase_value = 0 if arguments.phase == "bfs" else 1
        capture = capture[capture["search_phase"] == phase_value]
        if capture.size == 0:
            raise ValueError(f"No {arguments.phase} expansions were captured.")

    print(f"Reading exploration capture from: {capture_path}")
    print(f"Search phase: {arguments.phase}")
    print(f"Expanded states: {len(capture):,}")
    print(f"Unique map cells: {len(set(zip(capture['x'], capture['y']))):,}")
    print(f"State-time range: {capture['time'].min()} to {capture['time'].max()}")

    show_static_plots(
        capture,
        costmap,
        x_size,
        y_size,
        robot_x,
        robot_y,
        target_trajectory,
    )

    animation = None
    if arguments.animate:
        animation = show_animation(
            capture,
            costmap,
            x_size,
            y_size,
            arguments.max_animation_points,
        )

    plt.show()
    return animation


if __name__ == "__main__":
    main()
