"""Plots and numbers of recorded lab flights: python scripts/plot_lab_flights.py <folder with tryN-bag> [out folder]."""

import sys
from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader

DRONES = ["cf1", "cf2", "cf3"]
WINDOW_BODY = "Ventana1"
# The rules of krazy8_bringup/config/checker.yaml (lengths in m, times in s)
RULES = dict(
    min_height=0.50,
    window_radius=0.30,
    drone_radius=0.07,
    min_separation=0.15,
    formation_min=0.25,
    formation_max=0.30,
    setpoint_timeout=0.3,
    watchdog=0.6,
    hover_tolerance=0.05,
)
TOPICS = ["/poses", "/krazy8/mission_status", "/krazy8/setpoints", "/krazy8/plan", "/goal/pose", "/rosout"]
TOPICS += [f"/{d}/cmd_full_state" for d in DRONES]


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def xyz(p):
    return [p.x, p.y, p.z]


def load(bag):
    """Read one bag folder into arrays; times are seconds since the first message (receive time for unstamped ones)."""
    d = dict(poses={}, window=[], phases=[], setpoints={}, cmd={}, plan=[], goal=None, log=[])
    with AnyReader([Path(bag)]) as r:
        t0 = r.start_time * 1e-9
        d["t0"], d["duration"] = t0, (r.end_time - r.start_time) * 1e-9
        raw = {name: [] for name in DRONES}
        sp = {name: [] for name in DRONES}
        cmd = {name: [] for name in DRONES}
        win = []
        for c, t, data in r.messages(connections=[c for c in r.connections if c.topic in TOPICS]):
            m = r.deserialize(data, c.msgtype)
            rx = t * 1e-9 - t0
            if c.topic == "/poses":
                for p in m.poses:
                    if p.name in raw:
                        raw[p.name].append([stamp(m) - t0] + xyz(p.pose.position))
                    elif p.name == WINDOW_BODY:
                        o = p.pose.orientation
                        win.append([stamp(m) - t0] + xyz(p.pose.position) + [o.x, o.y, o.z, o.w])
            elif c.topic == "/krazy8/mission_status":
                d["phases"].append((rx, m.state, m.level, list(m.drone_names)))
            elif c.topic == "/krazy8/setpoints":
                for i, name in enumerate(m.drone_names):
                    sp[name].append([stamp(m) - t0] + xyz(m.position[i]))
            elif c.topic.endswith("/cmd_full_state"):
                cmd[c.topic.split("/")[1]].append([stamp(m) - t0] + xyz(m.pose.position))
            elif c.topic == "/krazy8/plan":
                d["plan"].append(
                    dict(
                        id=m.plan_id,
                        dt=m.dt,
                        labels=list(m.labels),
                        names=list(m.drone_names),
                        pos=[np.array([xyz(p) for p in dr.position]) for dr in m.drones],
                    )
                )
            elif c.topic == "/goal/pose" and d["goal"] is None:
                d["goal"] = np.array(xyz(m.pose.position))
            elif c.topic == "/rosout" and m.name in ("mission_node", "crazyflie_server", "planner_node"):
                d["log"].append((rx, m.name, m.msg))
    d["poses"] = {k: np.array(v) for k, v in raw.items() if v}
    d["setpoints"] = {k: np.array(v) for k, v in sp.items() if v}
    d["cmd"] = {k: np.array(v) for k, v in cmd.items() if v}
    d["window"] = np.array(win)
    return d


def phase_times(d):
    """First time of each mission state."""
    out = {}
    for t, state, _, _ in d["phases"]:
        out.setdefault(state, t)
    return out


def phase_spans(d):
    """(start, end, state) for each mission state until the last message of the bag."""
    ph = d["phases"]
    return [(ph[i][0], ph[i + 1][0] if i + 1 < len(ph) else d["duration"], ph[i][1]) for i in range(len(ph))]


def outcome(d):
    """Short outcome of a try: DONE, the abort reason, or why nobody took off."""
    states = [p[1] for p in d["phases"]]
    log = [m for _, _, m in d["log"]]
    if "DONE" in states:
        return "DONE"
    extra = " (firmware EBUSY)" if any("EBUSY" in m for m in log) else ""
    extra = " (arm refused)" if any("arm(1) refused" in m for m in log) else extra
    for m in log:
        if "-> ABORTED (" in m:
            return m.split("-> ABORTED (")[1].rstrip(")").replace("commander emergency: ", "") + extra
    kinds = [m.split("refused: ")[1].split(" ")[0] for m in log if m.startswith("mission: refused: ")]
    return "no flight: goals refused (" + ", ".join(dict.fromkeys(kinds)) + ")"


def window_frame(d):
    """Window centre and its in-plane axes: u horizontal, v up-ish, n the normal (local x of the body)."""
    w = d["window"]
    ph = phase_times(d)
    sel = w[(w[:, 0] >= ph.get("TAKEOFF", 0)) & (w[:, 0] <= ph.get("DONE", d["duration"]))]
    row = np.median(sel if len(sel) else w, axis=0)
    c, (qx, qy, qz, qw) = row[1:4], row[4:8] / np.linalg.norm(row[4:8])
    n = np.array([1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy + qw * qz), 2 * (qx * qz - qw * qy)])
    u = np.cross([0, 0, 1], n)
    u /= np.linalg.norm(u)
    return c, u, np.cross(n, u), n


def at(track, t):
    """Positions of a [t, x, y, z] track at times t."""
    return np.stack([np.interp(t, track[:, 0], track[:, i]) for i in (1, 2, 3)], axis=1)


def crossings(d, name, frame, t_from, t_to):
    """Times and in-plane (u, v) offsets from the window centre where a drone's path crosses the wall plane."""
    c, u, v, n = frame
    p = d["poses"][name]
    p = p[(p[:, 0] >= t_from) & (p[:, 0] <= t_to)]
    sd = (p[:, 1:] - c) @ n
    out = []
    for i in np.nonzero(sd[:-1] * sd[1:] < 0)[0]:
        f = sd[i] / (sd[i] - sd[i + 1])
        q = p[i, 1:] + f * (p[i + 1, 1:] - p[i, 1:]) - c
        out.append((p[i, 0] + f * (p[i + 1, 0] - p[i, 0]), q @ u, q @ v))
    return out


def stream_gaps(d):
    """Setpoint gaps (s) from the first streamed setpoint to the first one after the last, with their times."""
    s = d["setpoints"]["cf1"][:, 0]
    a, b = d["cmd"]["cf1"][0, 0], d["cmd"]["cf1"][-1, 0]
    s = s[(s >= a) & (s <= s[s > b][0] if (s > b).any() else b)]
    return s[1:], np.diff(s)


def lag_curve(d, name, shifts):
    """3-D error between setpoints and the mocap read `shift` seconds later, for each shift (setpoint times)."""
    s, p = d["setpoints"][name], d["poses"][name]
    a, b = d["cmd"][name][0, 0], d["cmd"][name][-1, 0]
    s = s[(s[:, 0] >= a) & (s[:, 0] <= b)]
    return s[:, 0], np.array([np.linalg.norm(at(p, s[:, 0] + sh) - s[:, 1:], axis=1) for sh in shifts])


def metrics(d):
    """The numbers of a try that reached STREAM (None for the others)."""
    if "STREAM" not in phase_times(d) or not d["cmd"]:
        return None
    ph = phase_times(d)
    names = list(d["cmd"])
    end = ph.get("LAND", ph.get("ABORTED", d["duration"]))
    fly = (ph["STREAM"], end)
    m = dict(names=names, level=len(names), phases=ph)
    m["min_z"] = {
        n: float(d["poses"][n][(d["poses"][n][:, 0] >= fly[0]) & (d["poses"][n][:, 0] <= fly[1]), 3].min())
        for n in names
    }
    t = d["poses"][names[0]][:, 0]
    t = t[(t >= fly[0]) & (t <= fly[1])]
    m["pairs"] = {}
    for i, a in enumerate(names):
        for b in names[i + 1 :]:
            m["pairs"][f"{a}-{b}"] = (t, np.linalg.norm(at(d["poses"][a], t) - at(d["poses"][b], t), axis=1))
    m["min_pair"] = {k: float(v[1].min()) for k, v in m["pairs"].items()}
    m["window"] = {}
    if "OUTBOUND" in ph and "window" in d and len(d["window"]):
        frame = window_frame(d)
        for n in names:
            m["window"][n] = [(t_c, *uv, float(np.hypot(*uv))) for t_c, *uv in crossings(d, n, frame, *fly)]
    gaps_t, gaps = stream_gaps(d)
    m["gaps"], m["gaps_t"] = gaps, gaps_t
    m["stream_s"] = (d["cmd"][names[0]][0, 0], d["cmd"][names[0]][-1, 0])
    m["rate_hz"] = (len(d["cmd"][names[0]]) - 1) / (m["stream_s"][1] - m["stream_s"][0])
    shifts = np.arange(0, 0.4001, 0.005)
    m["shifts"], m["track"] = shifts, {}
    for n in names:
        ts, e = lag_curve(d, n, shifts)
        med = np.median(e, axis=1)
        k = int(np.argmin(med))
        m["track"][n] = dict(t=ts, e0=e[0], ebest=e[k], shift=float(shifts[k]), med_curve=med)
    cmd, sp = d["cmd"][names[0]], d["setpoints"][names[0]]
    m["cmd_vs_setpoint"] = float(np.abs(at(sp, cmd[:, 0]) - cmd[:, 1:]).max())
    if "DONE" in ph:
        m["land"], m["min_above_pad"] = {}, {}
        for n in names:
            p = d["poses"][n]
            home = p[p[:, 0] < ph["TAKEOFF"], 1:][-120:].mean(axis=0)
            m["min_above_pad"][n] = m["min_z"][n] - float(home[2])
            fin = p[(p[:, 0] >= ph["DONE"] - 0.5) & (p[:, 0] <= ph["DONE"]), 1:].mean(axis=0)
            m["land"][n] = (float(np.hypot(*(fin - home)[:2])), float((fin - home)[2]))
        if d["goal"] is not None and "HOLD" in ph:
            tt = np.arange(ph["HOLD"], ph["RETURN"], 0.01)
            centre = np.mean([at(d["poses"][n], tt) for n in names], axis=0)
            dist = np.linalg.norm(centre - d["goal"], axis=1)
            m["hold"] = dict(
                duration=ph["RETURN"] - ph["HOLD"],
                end_dist=float(dist[-1]),
                in_tol_s=float((dist < RULES["hover_tolerance"]).sum() * 0.01),
            )
    return m


# ---------------------------------------------------------------- figures

COLORS = {"cf1": "#0072B2", "cf2": "#D55E00", "cf3": "#009E73"}
INK, MUTED, GRID = "#222222", "#6b6b6b", "#e3e3e3"
PHASE_COLORS = {
    "IDLE": "#ececec",
    "WAIT_GOAL": "#ececec",
    "PLANNING": "#ececec",
    "BETWEEN": "#ececec",
    "TAKEOFF": "#56B4E9",
    "REPLAN": "#56B4E9",
    "STREAM": "#56B4E9",
    "OUTBOUND": "#0072B2",
    "HOLD": "#CC79A7",
    "RETURN": "#E69F00",
    "LAND": "#009E73",
    "DONE": "#009E73",
    "ABORTED": "#c0392b",
}
PHASE_LEGEND = ["WAIT_GOAL", "TAKEOFF", "OUTBOUND", "HOLD", "RETURN", "LAND"]


def setup_plot():
    import matplotlib

    matplotlib.use("Agg")
    import mpl_toolkits  # Ubuntu's matplotlib nspkg pre-registers an old mplot3d: look in the venv's copy first

    mpl_toolkits.__path__.insert(0, str(Path(matplotlib.__file__).parent.parent / "mpl_toolkits"))
    import matplotlib.pyplot as plt

    plt.rcParams.update(
        {
            "font.size": 9,
            "axes.edgecolor": MUTED,
            "axes.labelcolor": INK,
            "xtick.color": MUTED,
            "ytick.color": MUTED,
            "axes.grid": True,
            "grid.color": GRID,
            "grid.linewidth": 0.6,
            "axes.spines.top": False,
            "axes.spines.right": False,
            "savefig.dpi": 140,
            "figure.facecolor": "white",
            "axes.titlesize": 10,
        }
    )
    return plt


def shade_phases(ax, d, label=False, t_min=None, t_max=None):
    for a, b, state in phase_spans(d):
        if state in ("TAKEOFF", "STREAM", "OUTBOUND", "HOLD", "RETURN", "LAND", "REPLAN"):
            ax.axvspan(max(a, t_min or a), min(b, t_max or b), color=PHASE_COLORS[state], alpha=0.12, lw=0)
            lo, hi = max(a, t_min or a), min(b, t_max or b)
            if label and hi - lo > 0.06 * ((t_max or 1) - (t_min or 0)) and state not in ("STREAM", "REPLAN"):
                ax.text(lo, 1.01, state, transform=ax.get_xaxis_transform(), fontsize=7, color=MUTED)


def overview(plt, D, path):
    import datetime as dt

    fig, ax = plt.subplots(figsize=(10, 5.2))
    tz = dt.timezone(dt.timedelta(hours=-3))
    for row, (n, d) in enumerate(sorted(D.items())):
        y = len(D) - row
        end = d["duration"]
        for a, b, state in phase_spans(d):
            if state in ("DONE", "ABORTED"):
                end = a
                ax.plot(a, y, marker="o" if state == "DONE" else "X", ms=8, color=PHASE_COLORS[state], mec=INK, mew=0.5)
            else:
                ax.barh(y, b - a, left=a, height=0.62, color=PHASE_COLORS[state], lw=0)
        ax.text(end + 4, y, outcome(d), va="center", fontsize=8, color=INK)
        clock = dt.datetime.fromtimestamp(d["t0"], tz).strftime("%H:%M")
        ax.text(
            -3,
            y,
            f"try {n} · L{max((p[2] for p in d['phases']), default=1)} · {clock}",
            ha="right",
            va="center",
            fontsize=8,
        )
    ax.set_yticks([])
    ax.set_xlim(0, 260)
    ax.set_ylim(0.3, len(D) + 0.7)
    ax.set_xlabel("time since the start of each bag (s); circle: DONE, cross: aborted")
    ax.set_title("The 12 tries of the slot, coloured by mission phase (clock: local time, 14 Dec)")
    ax.grid(axis="y", visible=False)
    ax.spines["left"].set_visible(False)
    handles = [plt.Rectangle((0, 0), 1, 1, color=PHASE_COLORS[s]) for s in PHASE_LEGEND]
    ax.legend(
        handles,
        ["waiting (goal, planning)", "takeoff, replan, stream", "outbound", "hold", "return", "land"],
        loc="upper center",
        bbox_to_anchor=(0.5, -0.12),
        ncol=6,
        frameon=False,
        fontsize=8,
    )
    fig.subplots_adjust(left=0.17, right=0.98, bottom=0.2)
    fig.savefig(path)
    plt.close(fig)


def room_box(ax3):
    lo, hi = (-2, -2, 0), (2, 2, 2)
    for x in (lo[0], hi[0]):
        for y in (lo[1], hi[1]):
            ax3.plot([x, x], [y, y], [0, 2], color=MUTED, lw=0.5)
    for z in (0, 2):
        ax3.plot([-2, 2, 2, -2, -2], [-2, -2, 2, 2, -2], [z] * 5, color=MUTED, lw=0.5)


def wall_extent(c, u):
    """Parameters (t0, t1) where the line c + t*u (horizontal) enters and leaves the 4 x 4 m room."""
    lo, hi = -np.inf, np.inf
    for k in (0, 1):
        if abs(u[k]) > 1e-9:
            a, b = (-2 - c[k]) / u[k], (2 - c[k]) / u[k]
            lo, hi = max(lo, min(a, b)), min(hi, max(a, b))
    return lo, hi


def flight_figure(plt, d, m, n, path):
    fig = plt.figure(figsize=(15, 4.9))
    grid = fig.add_gridspec(1, 3, width_ratios=[1, 1.15, 1.25])
    ax_top, ax_side = fig.add_subplot(grid[0]), fig.add_subplot(grid[1])
    ax3 = fig.add_subplot(grid[2], projection="3d")
    ph = phase_times(d)
    c, u, v, nrm = window_frame(d)
    th = np.linspace(0, 2 * np.pi, 80)
    ring = c + RULES["window_radius"] * (np.cos(th)[:, None] * u + np.sin(th)[:, None] * v)
    plan = d["plan"][-1]
    for name in m["names"]:
        col = COLORS[name]
        p = d["poses"][name]
        p = p[(p[:, 0] >= ph["TAKEOFF"]) & (p[:, 0] <= ph.get("DONE", d["duration"]))]
        s = d["setpoints"][name]
        s = s[(s[:, 0] >= m["stream_s"][0]) & (s[:, 0] <= m["stream_s"][1])]
        pl = plan["pos"][plan["names"].index(name)]
        for ax, (i, j) in ((ax_top, (1, 2)), (ax_side, (1, 3))):
            ax.plot(
                pl[:, i - 1],
                pl[:, j - 1],
                color="#9a9a9a",
                lw=1.6,
                alpha=0.7,
                label="plan" if name == m["names"][0] else None,
            )
            ax.plot(
                s[:, i],
                s[:, j],
                color=INK,
                lw=1,
                ls=(0, (3, 2)),
                label="setpoints sent" if name == m["names"][0] else None,
            )
            ax.plot(p[:, i], p[:, j], color=col, lw=1.4, label=f"mocap {name}")
        ax3.plot(pl[:, 0], pl[:, 1], pl[:, 2], color="#9a9a9a", lw=1.4, alpha=0.7)
        ax3.plot(s[:, 1], s[:, 2], s[:, 3], color=INK, lw=0.8, ls=(0, (3, 2)))
        ax3.plot(p[:, 1], p[:, 2], p[:, 3], color=col, lw=1.3)
        home = d["poses"][name][d["poses"][name][:, 0] < ph["TAKEOFF"], 1:][-120:].mean(axis=0)
        ax_top.plot(home[0], home[1], marker="s", ms=6, color=col, mec=INK)
        ax_side.plot(home[0], home[2], marker="s", ms=6, color=col, mec=INK)
        ax3.scatter(*home, marker="s", s=22, color=col, edgecolor=INK)
    # wall (a line through the window, with the opening left out), window, goal
    t_lo, t_hi = wall_extent(c, u)
    for a_t, b_t in ((t_lo, -RULES["window_radius"]), (RULES["window_radius"], t_hi)):
        a, b = c[:2] + a_t * u[:2], c[:2] + b_t * u[:2]
        ax_top.plot([a[0], b[0]], [a[1], b[1]], color="#444444", lw=3, solid_capstyle="butt")
    ax_side.plot(ring[:, 0], ring[:, 2], color="#444444", lw=2)
    ax_side.plot([c[0], c[0]], [0, c[2] - RULES["window_radius"]], color="#444444", lw=3)
    ax_side.plot([c[0], c[0]], [c[2] + RULES["window_radius"], 2], color="#444444", lw=3)
    ax3.plot(ring[:, 0], ring[:, 1], ring[:, 2], color="#444444", lw=2)
    corners = np.array([c + t_hi * u, c + t_lo * u])
    quad = np.array([[*corners[0][:2], 0], [*corners[1][:2], 0], [*corners[1][:2], 2], [*corners[0][:2], 2]])
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    ax3.add_collection3d(Poly3DCollection([quad], facecolor="#888888", alpha=0.12, edgecolor="none"))
    g = d["goal"]
    ax_top.plot(g[0], g[1], marker="*", ms=12, color="#c0392b", ls="", label="goal")
    ax_side.plot(g[0], g[2], marker="*", ms=12, color="#c0392b", ls="")
    ax3.scatter(*g, marker="*", s=80, color="#c0392b")
    room_box(ax3)
    ax_top.add_patch(plt.Rectangle((-2, -2), 4, 4, fill=False, ec=MUTED, lw=1))
    ax_side.add_patch(plt.Rectangle((-2, 0), 4, 2, fill=False, ec=MUTED, lw=1))
    ax_top.set(xlim=(-2.2, 2.2), ylim=(-2.2, 2.2), xlabel="x (m)", ylabel="y (m)", title="Top view", aspect="equal")
    ax_side.set(
        xlim=(-2.2, 2.2),
        ylim=(-0.1, 2.1),
        xlabel="x (m)",
        ylabel="z (m)",
        title="Side view (looking along y)",
        aspect="equal",
    )
    ax3.set(xlim=(-2, 2), ylim=(-2, 2), zlim=(0, 2), xlabel="x (m)", ylabel="y (m)", zlabel="z (m)", title="3D view")
    ax3.set_box_aspect((1, 1, 0.5))
    ax3.view_init(elev=24, azim=-58)
    ax_top.legend(loc="lower right", fontsize=7, frameon=False)
    fig.suptitle(
        f"Try {n}: level {m['level']}, plan, setpoints sent and mocap path (squares: start pads, star: goal, "
        "thick grey: wall and window)",
        fontsize=10,
    )
    fig.tight_layout(rect=(0, 0, 0.97, 1))
    fig.savefig(path)
    plt.close(fig)


def timeseries_figure(plt, d, m, n, name, path):
    ph = phase_times(d)
    t_min, t_max = ph["TAKEOFF"] - 1, ph["DONE"] + 1
    fig, axes = plt.subplots(3, 1, figsize=(10, 6.4), sharex=True)
    p, s = d["poses"][name], d["setpoints"][name]
    p = p[(p[:, 0] >= t_min) & (p[:, 0] <= t_max)]
    s = s[(s[:, 0] >= m["stream_s"][0]) & (s[:, 0] <= m["stream_s"][1])]
    for ax, i, lab in zip(axes, (1, 2, 3), "xyz"):
        shade_phases(ax, d, label=(lab == "x"), t_min=t_min, t_max=t_max)
        ax.plot(p[:, 0], p[:, i], color=COLORS[name], lw=1.4, label=f"mocap {name}")
        ax.plot(s[:, 0], s[:, i], color=INK, lw=1, ls=(0, (3, 2)), label="setpoint sent (= /cf1/cmd_full_state)")
        ax.set_ylabel(f"{lab} (m)")
    axes[2].axhline(RULES["min_height"], color="#c0392b", lw=1)
    axes[2].text(t_min + 0.3, RULES["min_height"] + 0.03, "minimum flight height 0.50 m", color="#c0392b", fontsize=8)
    axes[2].set_xlabel("time since the start of the bag (s)")
    axes[0].legend(loc="upper right", fontsize=8, frameon=False)
    fig.suptitle(f"Try {n}, {name}: position against time (phases shaded)", fontsize=10)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def tracking_figure(plt, items, path):
    fig, axes = plt.subplots(
        len(items), 2, figsize=(11, 2.6 * len(items)), gridspec_kw=dict(width_ratios=[2.4, 1]), squeeze=False
    )
    for row, (n, d, m) in enumerate(items):
        ax, axl = axes[row]
        t_min, t_max = m["stream_s"]
        shade_phases(ax, d, t_min=t_min, t_max=t_max, label=(row == 0))
        for name in m["names"]:
            tr = m["track"][name]
            ax.plot(
                tr["t"],
                tr["e0"] * 100,
                color=COLORS[name],
                lw=0.9,
                label=f"{name}: median {np.median(tr['e0']) * 100:.1f} cm",
            )
            ax.plot(tr["t"], tr["ebest"] * 100, color=COLORS[name], lw=0.9, alpha=0.45, ls=(0, (1, 1.5)))
            axl.plot(m["shifts"] * 1000, tr["med_curve"] * 100, color=COLORS[name], lw=1.2)
            axl.plot(tr["shift"] * 1000, tr["med_curve"].min() * 100, "o", color=COLORS[name], ms=4)
        ax.set(xlim=(t_min, t_max), ylabel=f"try {n}: error (cm)")
        ax.legend(loc="upper right", fontsize=7, frameon=False, ncol=3)
        axl.set(xlabel="mocap read this much later (ms)" if row == len(items) - 1 else "", ylabel="median error (cm)")
        if row == len(items) - 1:
            ax.set_xlabel("time since the start of the bag (s)")
    axes[0][0].set_title(
        "Setpoint sent against mocap, 3-D error (solid: recorded; dotted: mocap shifted by the best lag)"
    )
    axes[0][1].set_title("Median error against the lag")
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def margins_figure(plt, items, path):
    fig, axes = plt.subplots(3, len(items), figsize=(4.3 * len(items), 10), squeeze=False)
    r_v, r_d = RULES["window_radius"], RULES["drone_radius"]
    for col, (n, d, m) in enumerate(items):
        ph = m["phases"]
        a0, a1, a2 = axes[:, col]
        t_min, t_max = ph["STREAM"], ph["LAND"]
        shade_phases(a0, d, t_min=t_min, t_max=t_max, label=True)
        for name in m["names"]:
            p = d["poses"][name]
            p = p[(p[:, 0] >= t_min) & (p[:, 0] <= t_max)]
            a0.plot(p[:, 0], p[:, 3], color=COLORS[name], lw=1.2, label=name)
        a0.axhline(RULES["min_height"], color="#c0392b", lw=1)
        a0.text(t_min + 0.3, RULES["min_height"] + 0.03, "minimum height 0.50 m", color="#c0392b", fontsize=7)
        a0.set_title(f"Try {n} (level {m['level']})", pad=16)
        a0.set(ylim=(0.3, 1.5), xlabel="time (s)", ylabel="height z (m)")
        a0.legend(fontsize=7, frameon=False, loc="upper left", ncol=3)
        if m["pairs"]:
            shade_phases(a1, d, t_min=t_min, t_max=t_max)
            for k, (t, dist) in m["pairs"].items():
                a1.plot(t, dist, lw=1.1, label=k)
            a1.axhline(RULES["min_separation"], color="#c0392b", lw=1)
            a1.text(
                t_min + 0.3, RULES["min_separation"] + 0.01, "minimum separation 0.15 m", color="#c0392b", fontsize=7
            )
            a1.axhspan(RULES["formation_min"], RULES["formation_max"], color=MUTED, alpha=0.15, lw=0)
            a1.text(
                t_max - 0.3,
                RULES["formation_max"] + 0.01,
                "formation band 0.25-0.30 m",
                color=MUTED,
                fontsize=7,
                ha="right",
            )
            a1.set(ylim=(0, 1.0), xlabel="time (s)", ylabel="distance between drones (m)")
            a1.legend(fontsize=7, frameon=False, loc="upper left", ncol=3)
        else:
            a1.text(0.5, 0.5, "one drone: no pairs", ha="center", transform=a1.transAxes, color=MUTED)
            a1.set_axis_off()
        th = np.linspace(0, 2 * np.pi, 100)
        a2.plot(r_v * np.cos(th), r_v * np.sin(th), color="#444444", lw=2)
        a2.plot((r_v - r_d) * np.cos(th), (r_v - r_d) * np.sin(th), color="#c0392b", lw=1, ls="--")
        a2.text(0, 0.36, "window r = 0.30 m; dashed: r - drone radius", ha="center", fontsize=7, color=MUTED)
        for name in m["names"]:
            for k, (_, uu, vv, miss) in enumerate(m["window"].get(name, [])):
                a2.plot(
                    uu,
                    vv,
                    marker="o" if k == 0 else "^",
                    ms=6,
                    color=COLORS[name],
                    ls="",
                    mec=INK,
                    mew=0.5,
                    label=f"{name} {'out' if k == 0 else 'back'}: {miss * 100:.1f} cm",
                )
        a2.set(
            xlim=(-0.4, 0.4),
            ylim=(-0.4, 0.4),
            aspect="equal",
            xlabel="across the window (m)",
            ylabel="up the window (m)",
        )
        a2.legend(fontsize=7, frameon=False, loc="upper center", ncol=2, bbox_to_anchor=(0.5, -0.22))
        a2.set_title("Crossing of the window plane\n(circle: outbound, triangle: return)", fontsize=8)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def gaps_figure(plt, items, path):
    fig, ax = plt.subplots(figsize=(10, 4.6))
    for k, (n, d, m) in enumerate(items):
        g = m["gaps"]
        jitter = (np.arange(len(g)) % 7 - 3) * 0.045
        ax.plot(k + jitter, g, ".", color="#0072B2", ms=3, alpha=0.5)
        big = g > RULES["setpoint_timeout"]
        ax.plot((k + jitter)[big], g[big], "o", color="#D55E00", ms=6, mec=INK, mew=0.5)
        ax.text(k, 0.0036, f"{(g > 0.1).sum()}", ha="center", fontsize=7, color=MUTED)
        end = outcome(d)
        ax.text(
            k,
            1.15,
            "DONE" if end == "DONE" else "lost",
            ha="center",
            fontsize=8,
            color="#2d7a3e" if end == "DONE" else "#c0392b",
        )
    ax.set_yscale("log")
    ax.set_ylim(0.003, 1.5)
    ax.set_xlim(-0.6, len(items) + 1.9)
    ax.set_xticks(range(len(items)), [f"try {n}" for n, _, _ in items])
    ax.axhline(RULES["setpoint_timeout"], color="#c0392b", lw=1)
    ax.text(len(items) - 0.3, 0.3, "0.3 s: default\nsetpoint_timeout", color="#c0392b", fontsize=8, va="center")
    ax.axhline(RULES["watchdog"], color=MUTED, lw=1, ls="--")
    ax.text(
        len(items) - 0.3,
        0.6,
        "0.6 s: timeout the lab\nflights are said to have used",
        color=MUTED,
        fontsize=8,
        va="center",
    )
    ax.set_ylabel("gap between consecutive setpoints (s, log scale)")
    ax.set_title(
        "Setpoint stream while streaming (the last gap of a lost try runs to the first setpoint after the stop).\n"
        "Orange: over 0.3 s. Number at the bottom: gaps over 0.1 s. Top: how the try ended.",
        fontsize=9,
    )
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def numbers_markdown(D, M):
    """The numbers quoted in docs/lab-flights.md, as Markdown tables."""
    out = [
        "# Numbers behind the lab flight plots",
        "",
        "Made by `scripts/plot_lab_flights.py`; times in s, lengths in m.",
        "",
    ]
    out += [
        "## Setpoint stream while streaming",
        "",
        "| try | stream from-to (bag s) | rate (Hz) | gaps > 0.3 s | longest gap (s) | gaps > 0.3 s in the whole bag | setpoints go on after the stream (s) | ended |",
        "|---|---|---|---|---|---|---|---|",
    ]
    for n, d in sorted(D.items()):
        m = M[n]
        if m:
            whole = (np.diff(d["setpoints"]["cf1"][:, 0]) > 0.3).sum()
            tail = d["setpoints"]["cf1"][-1, 0] - m["stream_s"][1]
            out.append(
                f"| {n} | {m['stream_s'][0]:.1f}-{m['stream_s'][1]:.1f} | {m['rate_hz']:.1f} | {(m['gaps'] > 0.3).sum()} | "
                f"{m['gaps'].max():.3f} | {whole} | {tail:.1f} | {outcome(d)} |"
            )
    out += [
        "",
        "## Setpoint against mocap (3-D distance at each setpoint time, while streaming)",
        "",
        "| try | drone | median (cm) | 95th pct (cm) | max (cm) | best lag (ms) | median at that lag (cm) | max at that lag (cm) |",
        "|---|---|---|---|---|---|---|---|",
    ]
    for n, d in sorted(D.items()):
        m = M[n]
        for name in m["names"] if m else []:
            t = m["track"][name]
            out.append(
                f"| {n} | {name} | {np.median(t['e0']) * 100:.1f} | {np.percentile(t['e0'], 95) * 100:.1f} | {t['e0'].max() * 100:.1f} | "
                f"{t['shift'] * 1000:.0f} | {np.median(t['ebest']) * 100:.1f} | {t['ebest'].max() * 100:.1f} |"
            )
    out += [
        "",
        "## Requirement margins of the tries that reached DONE",
        "",
        "| try | level | lowest flying height (m), absolute / above the pad | closest pair (m) | window miss, out / back (cm) | hold (s) | goal distance at the end of the hold (cm) | landing offset from home (cm) |",
        "|---|---|---|---|---|---|---|---|",
    ]
    for n, d in sorted(D.items()):
        m = M[n]
        if not m or "land" not in m:
            continue
        miss = ", ".join(f"{k}: " + " / ".join(f"{w[3] * 100:.1f}" for w in v) for k, v in m["window"].items())
        pair = ", ".join(f"{k} {v:.3f}" for k, v in m["min_pair"].items()) or "-"
        land = ", ".join(f"{k} {v[0] * 100:.1f}" for k, v in m["land"].items())
        out.append(
            f"| {n} | {m['level']} | {min(m['min_z'].values()):.3f} / {min(m['min_above_pad'].values()):.3f} | {pair} | {miss} | {m['hold']['duration']:.1f} | "
            f"{m['hold']['end_dist'] * 100:.1f} | {land} |"
        )
    return "\n".join(out) + "\n"


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    bags = sorted(Path(sys.argv[1]).glob("try*-bag"), key=lambda p: int(p.name[3:].split("-")[0]))
    out = Path(sys.argv[2]) if len(sys.argv) > 2 else Path(__file__).resolve().parent.parent / "docs" / "lab"
    out.mkdir(parents=True, exist_ok=True)
    D = {int(p.name[3:].split("-")[0]): load(p) for p in bags}
    M = {n: metrics(d) for n, d in D.items()}
    plt = setup_plot()
    overview(plt, D, out / "overview.png")
    done = [n for n in D if M[n] and "land" in M[n]]
    for n in (6, 8, 12):
        if n in done:
            flight_figure(plt, D[n], M[n], n, out / f"flight_try{n}.png")
    if 12 in done:
        timeseries_figure(plt, D[12], M[12], 12, "cf1", out / "timeseries_try12.png")
    shown = [(n, D[n], M[n]) for n in (6, 8, 12) if n in done]
    tracking_figure(plt, shown, out / "tracking.png")
    margins_figure(plt, shown, out / "margins.png")
    gaps_figure(plt, [(n, D[n], M[n]) for n in sorted(D) if M[n]], out / "gaps.png")
    (out / "numbers.md").write_text(numbers_markdown(D, M))
    print("wrote", ", ".join(sorted(p.name for p in out.iterdir())), "in", out)


if __name__ == "__main__":
    main()
