#!/usr/bin/env python3
"""Score Dynamic-LIO trajectories as in the paper (arXiv 2407.03590v2, Table V: RMSE of ATE).

usage: evaluate.py <data> <out> <sequence> [...]

ATE: RMSE of the position after a rigid alignment without scale. The denser of the two trajectories
is interpolated at the times of the sparser one; times inside a gap of over 1 s are not scored.
"""
import os
import sys

import numpy as np

PAPER = {"utbm_1": 13.92, "utbm_2": 16.09, "utbm_3": 9.10}  # Table V "Ours", metres
LIMIT = 1.25
MIN_POSES = 0.97
MAX_GAP = 1.0


def sample(track, times):
    """Interpolate a track; return the positions and which times are well inside it."""
    index = np.searchsorted(track[:, 0], times)
    good = (index > 0) & (index < len(track))
    near = np.clip(index, 1, len(track) - 1)
    good &= track[near, 0] - track[near - 1, 0] <= MAX_GAP
    return np.column_stack([np.interp(times, track[:, 0], track[:, i]) for i in (1, 2, 3)]), good


def pairs(poses, truth):
    """Return matching positions of the two trajectories."""
    begin, end = max(poses[0, 0], truth[0, 0]), min(poses[-1, 0], truth[-1, 0])
    count = [((t[:, 0] >= begin) & (t[:, 0] <= end)).sum() for t in (poses, truth)]
    if count[0] <= count[1]:
        other, good = sample(truth, poses[:, 0])
        return poses[good, 1:4], other[good]
    other, good = sample(poses, truth[:, 0])
    return other[good], truth[good, 1:4]


def errors(est, ref):
    """Return the position error of each pair after the best rigid alignment (Kabsch)."""
    est, ref = est - est.mean(axis=0), ref - ref.mean(axis=0)
    left, _, right = np.linalg.svd(est.T.dot(ref))
    flip = np.diag([1.0, 1.0, np.linalg.det(left.dot(right))])
    return est.dot(left.dot(flip).dot(right)) - ref


def rmse(error):
    """Root mean square length."""
    return float(np.sqrt((error ** 2).sum(axis=1).mean()))


def score(poses, truth):
    """Return the ATE, the horizontal ATE and the number of scored positions."""
    error = errors(*pairs(poses, truth))
    return rmse(error), rmse(error[:, :2]), len(error)


def main():
    """Score each sequence and print the result."""
    if len(sys.argv) < 4:
        raise SystemExit(__doc__)
    data, out, names = sys.argv[1], sys.argv[2], sys.argv[3:]
    node = os.environ.get("NODE", "lio_optimization")
    print("[demo] node {}{}; the UTBM config is not from the authors (docker/config/utbm.yaml)".format(
        node, ", as released" if node == "lio_optimization" else
        ": CHANGED CODE, not the authors' result (docker/build_variants.sh)"))
    good = True
    for name in names:
        path, count, loop = (os.path.join(out, name, f) for f in ("pose.txt", "scans.txt", "final_pose.txt"))
        if not (os.path.exists(path) and os.path.exists(count)):
            print("[demo] {}: no poses, or the player did not finish".format(name))
            good = False
            continue
        poses = np.loadtxt(path, ndmin=2)
        truth = np.loadtxt(os.path.join(data, name + "_gt.txt"), usecols=(0, 1, 2, 3))
        with open(count, encoding="ascii") as text:
            scans = int(text.read())
        ate, flat, used = score(poses, truth)
        share = len(poses) / scans
        passed = share >= MIN_POSES and ate <= LIMIT * PAPER[name]
        good = good and passed
        print("[demo] {}: ATE {:.2f} m, paper {:.2f}, limit {:.2f}: {}".format(
            name, ate, PAPER[name], LIMIT * PAPER[name], "ok" if passed else "NOT MET"))
        print("[demo] {}: {} poses for {} scans ({:.1%}), {} scored, largest gap {:.2f} s; "
              "horizontal ATE {:.2f} m".format(name, len(poses), scans, share, used,
                                               np.diff(poses[:, 0]).max(), flat))
        if os.path.exists(loop):
            frames = np.loadtxt(loop, ndmin=2)
            print("[demo] {}: with loop closure ATE {:.2f} m, horizontal {:.2f} m, {} key frames "
                  "(not used for the result)".format(name, *score(frames, truth)[:2], len(frames)))
    print("[demo] RESULT: {}".format("PASS" if good else "FAIL"))


if __name__ == "__main__":
    main()
