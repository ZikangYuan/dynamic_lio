#!/usr/bin/env python3
"""Preservation and rejection rate (PR, RR) of the dynamic point detection on SemanticKITTI windows.

usage: kitti.py poses <sequence dir> <first> <last> <pose file>
       kitti.py score <sequence dir> <first> <last> <pose file> <dir of kitti_windows>

A stand-in for the lost KITTI code of the authors, see kitti_windows.cpp: their detection, given SuMa poses.
PR and RR follow the evaluation of ERASOR: maps of 0.2 m voxels, whose centroid takes the label of the nearest
point; a static voxel of the ground truth is preserved, and a dynamic one is not rejected, if the nearest point
of the estimated map is of the same kind and closer than half the voxel diagonal. The ground truth map
is built here, in the same way, from all labelled points of the window. Points nearer than 2.7 m (the car) are left out.
"""
import pathlib
import sys

import numpy as np
from scipy.spatial import cKDTree

DYNAMIC = np.array([252, 253, 254, 255, 256, 257, 259])
VOXEL = 0.2
BODY = 2.7
PAPER = {"00": (90.36, 90.73), "01": (88.43, 88.41), "02": (88.25, 86.22), "05": (90.31, 85.84),
         "07": (89.28, 87.34)}  # Tables II and III, "Ours"


def lidar_poses(sequence, first, last):
    """Return the LiDAR poses of the window, relative to its first scan (SuMa poses are of the camera)."""
    calib = [line.split() for line in (sequence / "calib.txt").read_text().splitlines()]
    velo = [np.array(row[1:], float).reshape(3, 4) for row in calib if row and row[0] == "Tr:"][0]
    velo = np.vstack([velo, [0, 0, 0, 1]])
    rows = np.loadtxt(sequence / "poses.txt")[first:last + 1].reshape(-1, 3, 4)
    poses = np.array([np.linalg.inv(velo) @ np.vstack([row, [0, 0, 0, 1]]) @ velo for row in rows])
    return np.linalg.inv(poses[0]) @ poses


def voxelize(xyz, dynamic):
    """Return the centroid of each voxel and the label of the point nearest to it."""
    cells = np.floor(xyz / VOXEL).astype(np.int64)
    cells -= cells.min(axis=0)
    size = cells.max(axis=0) + 1
    keys = (cells[:, 2] * size[1] + cells[:, 1]) * size[0] + cells[:, 0]
    _, inverse, counts = np.unique(keys, return_inverse=True, return_counts=True)
    centres = np.stack([np.bincount(inverse, weights=xyz[:, i]) / counts for i in range(3)], axis=1)
    return centres, dynamic[cKDTree(xyz).query(centres)[1]]


def make_map(scans, poses):
    """Join labelled scans in the frame of the first one."""
    points, labels = [], []
    for (xyz, dynamic), pose in zip(scans, poses):
        far = np.hypot(xyz[:, 0], xyz[:, 1]) >= BODY
        cloud, label = voxelize(xyz[far] @ pose[:3, :3].T + pose[:3, 3], dynamic[far])
        points.append(cloud)
        labels.append(label)
    return voxelize(np.concatenate(points), np.concatenate(labels))


def find(scan, xyz):
    """Return the index in the scan of each point; the coordinates are copies, so they are equal."""
    def key(points):
        bits = np.ascontiguousarray(points).view(np.uint32).astype(np.uint64)
        return bits[:, 0] * np.uint64(73856093) + bits[:, 1] * np.uint64(6700417) + (bits[:, 2] << np.uint64(31))

    keys = key(scan)
    order = np.argsort(keys)
    index = order[np.minimum(np.searchsorted(keys[order], key(xyz)), len(order) - 1)]
    if not np.array_equal(scan[index], xyz):
        raise SystemExit("[kitti] the output does not match the input")
    return index


def rates(truth, estimate):
    """Return PR and RR in per cent."""
    distance, index = cKDTree(estimate[0]).query(truth[0])
    same = (distance < VOXEL * np.sqrt(3) / 2) & (estimate[1][index] == truth[1])
    static = ~truth[1]
    return 100.0 * same[static].mean(), 100.0 * (1.0 - same[truth[1]].mean())


def main():
    """Write the poses or print the score of one window."""
    sequence, first, last = pathlib.Path(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4])
    poses = lidar_poses(sequence, first, last)
    if sys.argv[1] == "poses":
        np.savetxt(sys.argv[5], poses[:, :3, :].reshape(-1, 12), fmt="%.12g")
        return
    raw, seen, kept, simple = [], [], [], []
    points = np.zeros((2, 2), int)  # static and dynamic points: all, removed
    for frame in range(first, last + 1):
        scan = np.fromfile(sequence / "velodyne" / f"{frame:06d}.bin", np.float32).reshape(-1, 4)[:, :3]
        label = np.fromfile(sequence / "labels" / f"{frame:06d}.label", np.uint32) & 0xFFFF
        dynamic = np.isin(label, DYNAMIC)
        raw.append((scan.astype(float), dynamic))
        found = np.fromfile(pathlib.Path(sys.argv[6]) / f"{frame:06d}.f32", np.float32).reshape(-1, 4)
        index = find(scan, found[:, :3])
        code, xyz, dynamic = found[:, 3].astype(int), found[:, :3].astype(float), dynamic[index]
        removed = (code == 1) | (code == 3)
        seen.append((xyz, dynamic))
        kept.append((xyz[~removed], dynamic[~removed]))
        simple.append((xyz[code != 1], dynamic[code != 1]))
        for kind in (0, 1):
            points[kind] += [(dynamic == kind).sum(), (removed & (dynamic == kind)).sum()]
    truth = make_map(raw, poses)
    name = sequence.name
    print("[kitti] {}: {} scans, PR {:.2f} % (paper {:.2f}), RR {:.2f} % (paper {:.2f})".format(
        name, len(raw), *[v for pair in zip(rates(truth, make_map(kept, poses)), PAPER[name]) for v in pair]))
    print("[kitti] {}: without the second decision PR {:.2f} %, RR {:.2f} %; without any removal PR {:.2f} %, "
          "RR {:.2f} %".format(name, *rates(truth, make_map(simple, poses)), *rates(truth, make_map(seen, poses))))
    print("[kitti] {}: of the single points, {:.2f} % of the static are kept, {:.2f} % of the {} dynamic "
          "are removed".format(name, 100 - 100 * points[0, 1] / points[0, 0],
                               100 * points[1, 1] / points[1, 0], points[1, 0]), flush=True)


if __name__ == "__main__":
    main()
