"""60-drone 3D show. Run python -m drone_swarm.demo3d; drag the live view to rotate."""
import argparse
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from scipy.spatial.distance import cdist
from .simulation import SAFE, metrics, run_show
from .planner import formation3d


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--shape", choices=["helix", "x", "heart"], default="helix")
    parser.add_argument("--assignment", choices=["index", "minimum"], default="minimum")
    parser.add_argument("--gif", metavar="FILE", help="Save an animated GIF instead of opening the window")
    parser.add_argument("--replay", type=Path, help="Replay an experiment NPZ file")
    args = parser.parse_args()
    if args.replay:
        with np.load(args.replay) as replay:
            h = replay["positions"]
            goals = np.broadcast_to(replay["targets"], h.shape)
            dt = float(replay["dt"])
        labels = [args.replay.stem] * len(h)
    else:
        dt = 0.05
        h, goals, labels = run_show(args.assignment, dt, args.shape, formation3d, "sphere")

    fig = plt.figure(figsize=(11, 7), constrained_layout=True)
    grid = fig.add_gridspec(2, 2, height_ratios=[3, 1])
    ax = fig.add_subplot(grid[0, 0], projection="3d")
    top = fig.add_subplot(grid[0, 1])
    spacing = fig.add_subplot(grid[1, :])
    ax.set(xlim=(-6, 6), ylim=(-6, 6), zlim=(0, 14),
           xlabel="x (m)", ylabel="y (m)", zlabel="Altitude (m)")
    ax.set_box_aspect((12, 12, 14))
    ax.view_init(elev=18, azim=-74)
    top.set(xlim=(-6, 6), ylim=(-6, 6), aspect="equal",
            title="Top view", xlabel="x (m)", ylabel="y (m)")
    targets, = ax.plot([], [], [], "x", color="gray", ms=4, alpha=.5)
    normal, = ax.plot([], [], [], "o", color="tab:blue", ms=5)
    unsafe, = ax.plot([], [], [], "o", color="crimson", ms=7)
    links, = ax.plot([], [], [], color="crimson", lw=1.4)
    top_targets, = top.plot([], [], "x", color="gray", ms=4, alpha=.5, label="Target")
    top_normal, = top.plot([], [], "o", color="tab:blue", ms=5, label="Drone")
    top_unsafe, = top.plot([], [], "o", color="crimson", ms=7, label="Below spacing limit")
    top_links, = top.plot([], [], color="crimson", lw=1.4)
    top.legend(loc="upper right", fontsize=8)

    _, episodes, _, trace = metrics(h)
    spacing.plot((np.arange(len(trace)) + 0.5) * dt, trace, color="tab:blue", label="Closest pair")
    spacing.axhline(SAFE, color="crimson", linestyle="--", label=f"{SAFE:.3f} m limit")
    cursor = spacing.axvline(0, color="black", alpha=.5)
    spacing.set(xlabel="Simulated time (s)", ylabel="Separation (m)")
    spacing.legend(loc="upper right", fontsize=8)
    title = fig.suptitle("")

    def frame(k):
        pos = h[k]
        gap = cdist(pos, pos)
        np.fill_diagonal(gap, np.inf)
        flagged = gap.min(axis=1) < SAFE
        first, second = np.where(np.triu(gap < SAFE, k=1))
        segments = np.full((len(first), 3, 3), np.nan)
        segments[:, 0], segments[:, 1] = pos[first], pos[second]
        segments = segments.reshape(-1, 3)
        for artist, points in ((normal, pos[~flagged]), (unsafe, pos[flagged]),
                               (targets, goals[k]), (links, segments)):
            artist.set_data_3d(*points.T)
        for artist, points in ((top_normal, pos[~flagged]), (top_unsafe, pos[flagged]),
                               (top_targets, goals[k]), (top_links, segments)):
            artist.set_data(*points[:, :2].T)
        cursor.set_xdata([k * dt, k * dt])
        title.set_text(f"{labels[k]}   |   {k * dt:.3f} s   |   "
                       f"Closest pair {gap.min():.3f} m   |   {episodes} total episodes")

    frames = list(range(0, len(h), 2))
    if frames[-1] != len(h)-1:
        frames.append(len(h)-1)
    animation = FuncAnimation(fig, frame, frames=frames, interval=2000 * dt, repeat=True)
    if args.gif:
        animation.save(args.gif, writer="pillow", fps=1 / (2 * dt), dpi=80)
    else:
        plt.show()


if __name__ == "__main__":
    main()
