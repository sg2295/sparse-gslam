#!/usr/bin/env python3
"""Plot SLAM results: trajectory (poses.txt) and landmarks (landmarks.txt)."""

import argparse

import matplotlib.pyplot as plt


def load_poses(path):
    """Load poses.txt: one line per pose, 'x y theta' in metres/radians."""
    poses = []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            parts = line.split()
            if len(parts) >= 3:
                x, y, theta = float(parts[0]), float(parts[1]), float(parts[2])
                poses.append((x, y, theta))
    return poses


def load_landmarks(path):
    """Load landmarks.txt: each line is start_x start_y end_x end_y dist id rho theta."""
    segments = []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            parts = line.split()
            if len(parts) >= 6:
                sx, sy, ex, ey = float(parts[0]), float(parts[1]), float(parts[2]), float(parts[3])
                segments.append((sx, sy, ex, ey))
    return segments


def main():
    parser = argparse.ArgumentParser(description="Plot SLAM trajectory and landmarks")
    parser.add_argument("poses", nargs="?", default="poses.txt", help="poses.txt path")
    parser.add_argument("landmarks", nargs="?", default="landmarks.txt", help="landmarks.txt path")
    parser.add_argument("--out", "-o", help="Save figure to file instead of showing")
    args = parser.parse_args()

    poses = load_poses(args.poses)
    try:
        segments = load_landmarks(args.landmarks)
    except FileNotFoundError:
        segments = []

    fig, ax = plt.subplots()
    ax.set_aspect("equal")

    if poses:
        xs = [p[0] for p in poses]
        ys = [p[1] for p in poses]
        ax.plot(xs, ys, "b-", linewidth=1.5, label="trajectory")
        ax.plot(xs[0], ys[0], "go", markersize=8, label="start")
        ax.plot(xs[-1], ys[-1], "rs", markersize=8, label="end")

    for sx, sy, ex, ey in segments:
        ax.plot([sx, ex], [sy, ey], "k-", linewidth=0.8, alpha=0.7)

    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.legend(loc="best")
    ax.grid(True, alpha=0.3)
    ax.set_title("SLAM: trajectory and landmarks")

    if args.out:
        plt.savefig(args.out, dpi=150, bbox_inches="tight")
        print(f"Saved figure to {args.out}")
    else:
        plt.show()


if __name__ == "__main__":
    main()
