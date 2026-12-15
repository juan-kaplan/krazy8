"""Animate the example plan as a GIF: top view (wall, window, drones, trails) and a side view (x-z).

python3 tools/animate_plan.py OUT.gif [N] [params.yaml] [mission.yaml]
"""

import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml
from matplotlib.animation import FuncAnimation, PillowWriter

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from krazy8_core.geometry import window_from_pose  # noqa: E402
from krazy8_core.params import Params  # noqa: E402
from krazy8_core.plan import make_plan  # noqa: E402
from plot_plan import COLOURS  # noqa: E402

STEP = 4  # plan samples per frame (50 Hz / 4 = 12.5 frames per second)


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    n = int(sys.argv[2]) if len(sys.argv) > 2 else 3
    config = Path(__file__).resolve().parent.parent / "config"
    p = Params.from_dict(
        yaml.safe_load(Path(sys.argv[3] if len(sys.argv) > 3 else config / "example.yaml").read_text())
    )
    m = yaml.safe_load(Path(sys.argv[4] if len(sys.argv) > 4 else config / "example_mission.yaml").read_text())
    window = window_from_pose(m["window_center"], m["window_quat"], p.window_normal_axis, p.min_normal_horizontal)
    origins = np.array(m["origins"], float)[:n]
    plan = make_plan(origins + [0, 0, p.takeoff_height], origins, m["goal"], window, p)

    fig, (top, side) = plt.subplots(1, 2, figsize=(11, 5.5))
    lo, hi, c = p.room_min, p.room_max, window.center
    half = p.wall_thickness / 2
    for ax, (i, j), names in ((top, (0, 1), "xy"), (side, (0, 2), "xz")):
        ax.set(xlim=(lo[i], hi[i]), ylim=(lo[j], hi[j]), xlabel=f"{names[0]} [m]", ylabel=f"{names[1]} [m]")
        ax.set_aspect("equal")
    top.axvspan(c[0] - half, c[0] + half, color="tab:brown", alpha=0.5)  # wall slab, wall normal along x
    top.axvspan(c[0] - half - p.wall_clearance, c[0] + half + p.wall_clearance, color="tab:brown", alpha=0.12)
    side.axvspan(
        c[0] - half,
        c[0] + half,
        ymin=0,
        ymax=(c[2] - p.window_radius - lo[2]) / (hi[2] - lo[2]),
        color="tab:brown",
        alpha=0.5,
    )
    side.axvspan(
        c[0] - half,
        c[0] + half,
        ymin=(c[2] + p.window_radius - lo[2]) / (hi[2] - lo[2]),
        ymax=1,
        color="tab:brown",
        alpha=0.5,
    )
    dots = [ax.plot([], [], "o", ms=14)[0] for ax in (top, side) for _ in range(n)]
    trails = [ax.plot([], [], "-", lw=1, alpha=0.5)[0] for ax in (top, side) for _ in range(n)]
    title = fig.suptitle("")

    def draw(k):
        k *= STEP
        for a, ax_idx in ((0, (0, 1)), (1, (0, 2))):
            for d in range(n):
                x = plan.pos[d]
                dots[a * n + d].set_data([x[k, ax_idx[0]]], [x[k, ax_idx[1]]])
                dots[a * n + d].set_color(COLOURS[plan.label[k]])
                trails[a * n + d].set_data(x[: k + 1, ax_idx[0]], x[: k + 1, ax_idx[1]])
                trails[a * n + d].set_color("gray")
        title.set_text(f"t = {plan.t[k]:5.1f} s   {plan.label[k]}")
        return dots + trails

    frames = (len(plan.t) - 1) // STEP + 1
    FuncAnimation(fig, draw, frames=frames).save(sys.argv[1], writer=PillowWriter(fps=1 / (STEP * p.plan_dt)), dpi=70)


if __name__ == "__main__":
    main()
