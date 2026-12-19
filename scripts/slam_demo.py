"""Graph SLAM on a simulated drive: truth, dead reckoning and both solutions.
Or, with --log, on a drive recorded by the robot (scripts/record.py).

    uv run --with matplotlib python scripts/slam_demo.py [--seed 0] [--laps 1]
        [--no-closure] [--out slam.png]
    uv run --with matplotlib python scripts/slam_demo.py --log drive.jsonl
"""

import argparse
from itertools import combinations

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Ellipse

from pyrobot.slam import dead_reckoning, simulate, solve_linear, solve_nonlinear, without_loop_closure
from pyrobot.slam_log import read_log


def ellipse(ax, centre, cov, color):
    """95 % ellipse: its axes are the eigenvectors of the covariance."""
    values, vectors = np.linalg.eigh(cov)
    width, height = 2 * np.sqrt(5.991 * values)
    angle = np.degrees(np.arctan2(vectors[1, 0], vectors[0, 0]))
    ax.add_patch(Ellipse(centre, width, height, angle=angle, color=color, alpha=0.2, lw=0))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--laps", type=int, default=1)
    p.add_argument("--no-closure", action="store_true", help="do not recognise the first markers at the end")
    p.add_argument("--out", default="slam.png")
    p.add_argument("--log", help="a recorded drive, instead of the simulator")
    args = p.parse_args()

    truth = None
    if args.log:
        log = read_log(args.log)
    else:
        truth, log = simulate(np.random.default_rng(args.seed), laps=args.laps)
    if args.no_closure:
        log = without_loop_closure(log)
    linear, nonlinear = solve_linear(log), solve_nonlinear(log)
    dead = dead_reckoning(log)

    print(f"{len(log.headings)} stops, {len(log.sightings)} sightings")
    for name, poses in (("dead reckoning", dead), ("linear", linear.poses), ("nonlinear", nonlinear.poses)):
        if truth is None:
            break
        error = np.linalg.norm(poses[:, :2] - truth.poses[:, :2], axis=1)
        print(f"{name:15s} mean error {100 * error.mean():5.1f} cm, worst {100 * error.max():5.1f} cm")
    for name, s in (("linear", linear), ("nonlinear", nonlinear)):
        print(f"{name:15s} cost / dof = {s.cost:.1f} / {s.dof} = {s.reduced_cost:.2f}, {s.iterations} iteration(s)")

    if truth is None:
        print("distances between markers, to check with a tape (nonlinear):")
        for a, b in combinations(nonlinear.markers, 2):
            d = np.linalg.norm(nonlinear.markers[a] - nonlinear.markers[b])
            print(f"  {a} - {b}: {100 * d:.1f} cm")

    fig, axes = plt.subplots(1, 2, figsize=(13, 6.5), sharex=True, sharey=True)
    for ax, name, s in zip(axes, ("linear: gyro trusted", "nonlinear: headings solved"), (linear, nonlinear)):
        if truth:
            ax.plot(*truth.poses[:, :2].T, "k-", lw=1, label="truth")
        ax.plot(*dead[:, :2].T, "--", color="tab:red", lw=1, label="dead reckoning")
        ax.plot(*s.poses[:, :2].T, ".-", color="tab:blue", lw=1, label="graph")
        for pose, cov in zip(s.poses, s.pose_cov):
            ellipse(ax, pose[:2], cov, "tab:blue")
        for k, m in s.markers.items():
            if truth:
                ax.plot(*truth.markers[k], "k+", ms=10)
            ax.plot(*m, "s", color="tab:green", ms=4)
            ellipse(ax, m, s.marker_cov[k], "tab:green")
            ax.annotate(str(k), m, textcoords="offset points", xytext=(7, 7))
        ax.set_title(name)
        ax.set_xlabel("x (m)")
        ax.set_aspect("equal")
    axes[0].set_ylabel("y (m)")
    axes[0].legend(loc="center")
    fig.tight_layout()
    fig.savefig(args.out, dpi=110)
    print("saved", args.out)


if __name__ == "__main__":
    main()
