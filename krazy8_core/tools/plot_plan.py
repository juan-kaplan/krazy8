"""Build the example plan, print its rule checks and write two PNGs.

    python3 tools/plot_plan.py OUT_DIR [N] [params.yaml] [mission.yaml]

N drones (default 3), the first N origins of the mission file. Writes OUT_DIR/plan_3d.png and
OUT_DIR/plan_time.png.
"""

import sys
from itertools import combinations
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from krazy8_core.checks import check_plan  # noqa: E402
from krazy8_core.geometry import window_from_pose  # noqa: E402
from krazy8_core.params import Params  # noqa: E402
from krazy8_core.plan import make_plan  # noqa: E402

COLOURS = {
    "assemble": "tab:gray",
    "formation": "tab:blue",
    "morph": "tab:orange",
    "cross": "tab:red",
    "hold": "tab:green",
    "disassemble": "tab:gray",
}


def spans(label):
    """(first, last, label) index ranges of equal consecutive labels."""
    cuts = [0] + [i for i in range(1, len(label)) if label[i] != label[i - 1]] + [len(label)]
    return [(a, b - 1, label[a]) for a, b in zip(cuts, cuts[1:])]


def plot_3d(plan, window, p, path):
    ax = plt.figure(figsize=(8, 7)).add_subplot(projection="3d")
    lo, hi = p.room_min, p.room_max
    for a, b in combinations(np.array(np.meshgrid(*zip(lo, hi))).reshape(3, -1).T, 2):
        if np.count_nonzero(a != b) == 1:  # box edges
            ax.plot(*zip(a, b), color="k", lw=0.5)
    # Wall plane clipped to the room: u runs along the wall (horizontal), v is the other in-plane axis.
    n = window.normal
    u = np.cross([0, 0, 1], n)
    u /= np.linalg.norm(u)
    v = np.cross(n, u)
    e0, e1 = (window.center + a * (hi - lo)[:2].max() / 2 * u for a in (-1, 1))
    rect = [(e[0], e[1], z) for e, z in ((e0, lo[2]), (e1, lo[2]), (e1, hi[2]), (e0, hi[2]), (e0, lo[2]))]
    ax.plot(*zip(*rect), color="tab:brown", lw=0.8)
    th = np.linspace(0, 2 * np.pi, 100)
    ax.plot(
        *(window.center[:, None] + p.window_radius * (np.cos(th) * u[:, None] + np.sin(th) * v[:, None])),
        color="tab:brown",
        lw=2,
    )
    for i, x in enumerate(plan.pos):
        for a, b, lab in spans(plan.label):
            ax.plot(*x[a : b + 1].T, color=COLOURS[lab], lw=1.5)
        ax.text(*x[0], f"{i}")
    for lab, c in COLOURS.items():
        ax.plot([], [], color=c, label=lab)
    ax.legend(loc="upper left")
    ax.set(
        xlabel="x [m]", ylabel="y [m]", zlabel="z [m]", xlim=(lo[0], hi[0]), ylim=(lo[1], hi[1]), zlim=(lo[2], hi[2])
    )
    ax.set_box_aspect(hi - lo)
    plt.savefig(path, dpi=120, bbox_inches="tight")


def plot_time(plan, p, path):
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    for i, j in combinations(range(len(plan.pos)), 2):
        a1.plot(plan.t, np.linalg.norm(plan.pos[i] - plan.pos[j], axis=1), label=f"drones {i}-{j}")
    a1.axhspan(p.formation_min, p.formation_max, color="tab:green", alpha=0.2, label="formation band")
    a1.axhline(p.min_separation, color="r", ls="--", label="min separation")
    a1.set_ylabel("pair distance [m]")
    a1.legend(ncol=3)
    for i, v in enumerate(plan.vel):
        a2.plot(plan.t, np.linalg.norm(v, axis=1), label=f"drone {i}")
    a2.axhline(p.max_speed, color="r", ls="--", label="max speed")
    a2.set(xlabel="t [s]", ylabel="speed [m/s]")
    a2.legend(ncol=4)
    for a, b, lab in spans(plan.label):
        for ax in (a1, a2):
            ax.axvspan(plan.t[a], plan.t[b], color=COLOURS[lab], alpha=0.10)
        a2.text(plan.t[a], 0.02, lab, rotation=90, fontsize=7)
    plt.savefig(path, dpi=120, bbox_inches="tight")


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    n = int(sys.argv[2]) if len(sys.argv) > 2 else 3
    config = Path(__file__).resolve().parent.parent / "config"
    p = Params.from_dict(
        yaml.safe_load(Path(sys.argv[3] if len(sys.argv) > 3 else config / "example.yaml").read_text())
    )
    m = yaml.safe_load(Path(sys.argv[4] if len(sys.argv) > 4 else config / "example_mission.yaml").read_text())
    window = window_from_pose(m["window_center"], m["window_quat"], p.window_normal_axis, p.min_normal_horizontal)
    origins = np.array(m["origins"], float)[:n]
    plan = make_plan(origins + [0, 0, p.takeoff_height], origins, m["goal"], window, p)
    violations = check_plan(plan, window, p)
    print(f"{n} drones, {len(plan.t)} samples, {plan.t[-1]:.2f} s; {len(violations)} violations")
    for v in violations:
        print(f"  {v.rule} {v.who} t={v.t:.2f} value={v.value:.3f}")
    plot_3d(plan, window, p, out / "plan_3d.png")
    plot_time(plan, p, out / "plan_time.png")


if __name__ == "__main__":
    main()
