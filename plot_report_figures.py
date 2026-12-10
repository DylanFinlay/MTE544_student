import csv
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


# log paths
PART1_FWD = "part1_logs/forward_motion_newer_experiment_5sec_025speed/eval.csv"
PART1_LAT = "part1_logs/lateral_motion_newer_experiment_5sec_025speed/eval.csv"

GOAL_A_ODOM = "part2_logs/GoalA_Odom_Only/eval.csv"
GOAL_A_PF = "part2_logs/GoalA_Particle_Filter_Default/eval.csv"

GOAL_B_ODOM = "part2_logs/GoalB_Odom_Only/eval.csv"
GOAL_B_PF = "part2_logs/GoalB_Particle_Filter_Default/eval.csv"
GOAL_B_NP50 = "part2_logs/GoalB_Particle_Filter_NumParticles-50/eval.csv"
GOAL_B_LS05 = "part2_logs/GoalB_Particle_Filter_LaserSig-0-point-5/eval.csv"

SPAWN = (-3.5, -3.0)
GOAL_A = (0.0, 1.0)
GOAL_B = (4.0, 3.0)


def load_eval(path):
    # read eval.csv into dict of numpy arrays
    with open(path) as f:
        reader = csv.reader(f)
        headers = [h.strip() for h in next(reader) if h.strip()]
        rows = []
        for row in reader:
            vals = [v.strip() for v in row if v.strip()]
            if len(vals) == len(headers):
                rows.append([float(v) for v in vals])
    data = np.array(rows)
    return {h: data[:, i] for i, h in enumerate(headers)}


def align_odom(d):
    # align first odom sample to first ground-truth sample
    dth = d["gt_th"][0] - d["odom_th"][0]
    c, s = np.cos(dth), np.sin(dth)
    dx = d["odom_x"] - d["odom_x"][0]
    dy = d["odom_y"] - d["odom_y"][0]
    ox = d["gt_x"][0] + c * dx - s * dy
    oy = d["gt_y"][0] + s * dx + c * dy
    return ox, oy


def load_arena_obstacles(pgm_path="arena.pgm", res=0.05, origin=(-5.5, -4.5)):
    # load occupied cells from arena.pgm
    with open(pgm_path, "rb") as f:
        header = []
        while len(header) < 3:
            line = f.readline().strip()
            if line and not line.startswith(b"#"):
                header.append(line)
        w, h = map(int, header[1].split())
        img = np.frombuffer(f.read(w * h), dtype=np.uint8).reshape((h, w))
    rows, cols = np.where(img < 128)
    xs = origin[0] + (cols + 0.5) * res
    ys = origin[1] + (h - 1 - rows + 0.5) * res
    return xs, ys


def make_fig1():
    # part 1: forward vs lateral trajectories
    fwd = load_eval(PART1_FWD)
    lat = load_eval(PART1_LAT)

    fig, axes = plt.subplots(1, 2, figsize=(8.5, 4.0), sharex=True, sharey=True)
    trials = [
        (axes[0], fwd, "(a) Forward (vx = 0.25 m/s, ~5 s)"),
        (axes[1], lat, "(b) Lateral (vy = -0.25 m/s, ~5 s)"),
    ]

    for ax, d, title in trials:
        ox, oy = align_odom(d)
        ax.plot(d["gt_x"], d["gt_y"], "k-", lw=2, label="Ground truth")
        ax.plot(ox, oy, "r--", lw=1.8, label="Wheel odometry")
        ax.plot(d["gt_x"][0], d["gt_y"][0], "go", ms=6, label="Start")
        ax.plot(d["gt_x"][-1], d["gt_y"][-1], "kx", ms=7, mew=2, label="GT end")
        ax.plot(ox[-1], oy[-1], "r^", ms=6, label="Odom end")
        ax.set_title(title, fontsize=10)
        ax.set_xlabel("x [m]")
        ax.set_xlim(-3.9, -2.0)
        ax.set_ylim(-3.4, -1.5)
        ax.set_aspect("equal")
        ax.grid(True)
        ax.legend(loc="upper right", fontsize=8)

    axes[0].set_ylabel("y [m]")
    fig.tight_layout()
    fig.savefig("report_fig1.png", dpi=200)
    plt.close(fig)


def make_fig2():
    # part 2: odometry-only vs default PF for Goal A and Goal B
    obs_x, obs_y = load_arena_obstacles()
    ga_odom, ga_pf = load_eval(GOAL_A_ODOM), load_eval(GOAL_A_PF)
    gb_odom, gb_pf = load_eval(GOAL_B_ODOM), load_eval(GOAL_B_PF)

    fig, axes = plt.subplots(1, 2, figsize=(10.5, 4.8), sharex=True, sharey=True)
    panels = [
        (axes[0], ga_odom, ga_pf, GOAL_A, "(a) Goal A (0.0, 1.0)"),
        (axes[1], gb_odom, gb_pf, GOAL_B, "(b) Goal B (4.0, 3.0)"),
    ]

    for ax, d_odom, d_pf, goal, title in panels:
        ax.plot(obs_x, obs_y, ".", color="0.55", ms=1.5)
        ax.plot(d_odom["gt_x"], d_odom["gt_y"], "r-", lw=1.6, label="Odom-only GT")
        ax.plot(d_odom["loc_x"], d_odom["loc_y"], "r--", lw=1.4, label="Odom-only est.")
        ax.plot(d_pf["gt_x"], d_pf["gt_y"], "b-", lw=1.6, label="Default PF GT")
        ax.plot(d_pf["loc_x"], d_pf["loc_y"], "c--", lw=1.3, label="Default PF est.")
        ax.plot(SPAWN[0], SPAWN[1], "go", ms=7, label="Start")
        ax.plot(goal[0], goal[1], "m*", ms=10, label="Goal")
        ax.set_title(title, fontsize=10)
        ax.set_xlabel("x [m]")
        ax.set_xlim(-5.3, 5.3)
        ax.set_ylim(-4.3, 4.3)
        ax.set_aspect("equal")
        ax.grid(True)

    axes[0].set_ylabel("y [m]")
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="lower center", ncol=6, fontsize=8.5, frameon=True)
    fig.tight_layout(rect=[0, 0.08, 1, 1])
    fig.savefig("report_fig2.png", dpi=200)
    plt.close(fig)


def make_fig3():
    # part 2: Goal B position error vs simulation time for PF configs
    runs = [
        ("Default PF (N=500, laser_sig=0.1 m)", GOAL_B_PF, "C0"),
        ("PF: num_particles = 50", GOAL_B_NP50, "C1"),
        ("PF: laser_sig = 0.5 m", GOAL_B_LS05, "C2"),
    ]

    fig, ax = plt.subplots(figsize=(7.5, 3.4))
    for label, path, color in runs:
        d = load_eval(path)
        t = d["stamp"] - d["stamp"][0]
        err = np.hypot(d["loc_x"] - d["gt_x"], d["loc_y"] - d["gt_y"])
        ax.plot(t, err, color=color, lw=1.3, label=label)

    ax.set_title("Goal B Localization Position Error vs. Simulation Time", fontsize=10)
    ax.set_xlabel("Elapsed simulation time [s]")
    ax.set_ylabel("Position error [m]")
    ax.grid(True)
    ax.legend(loc="upper right", fontsize=8.5)
    fig.tight_layout()
    fig.savefig("report_fig3.png", dpi=200)
    plt.close(fig)


if __name__ == "__main__":
    make_fig1()
    make_fig2()
    make_fig3()
    print("saved report_fig1.png, report_fig2.png, report_fig3.png")
