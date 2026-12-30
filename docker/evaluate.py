"""Compare the trajectories with the stand-in reference and print the result of the demo.

usage: evaluate.py <results folder>
RPE and ATE follow kiss_icp/metrics/Metrics.cpp (KITTI translation error, Umeyama alignment) with the segment
lengths of the paper. The 100 m segment does not exist here, because the recorded path is 83 m long.
"""
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

LENGTHS = (1, 2, 5, 10, 20, 50)
BETAS = ("0.01", "0.1", "1", "10", "100", "none", "adaptive")
RPE_LIMIT, ATE_LIMIT = 2.97, 0.42  # worst Campus values of Kinematic-ICP in Table II
SCANS_3D, SCANS_2D = 1226, 4907


def load(path):
    data = np.atleast_2d(np.loadtxt(path))
    poses = np.tile(np.eye(4), (len(data), 1, 1))
    poses[:, :3, :3] = Rotation.from_quat(data[:, 4:8]).as_matrix()
    poses[:, :3, 3] = data[:, 1:4]
    return data[:, 0], poses


def pick(stamps, poses, wanted, tolerance):
    """Pose with the nearest time stamp for every wanted time."""
    index = np.abs(stamps[None, :] - wanted[:, None]).argmin(axis=1)
    if np.abs(stamps[index] - wanted).max() > tolerance:
        raise ValueError("time stamps do not match")
    return poses[index]


def rpe(reference, estimate):
    steps = np.linalg.norm(np.diff(reference[:, :3, 3], axis=0), axis=1)
    distance = np.r_[0.0, np.cumsum(steps)]
    errors = []
    for first in range(0, len(reference), 10):
        for length in LENGTHS:
            last = np.searchsorted(distance, distance[first] + length, side="right")
            if last < len(distance):
                truth = np.linalg.inv(reference[first]) @ reference[last]
                result = np.linalg.inv(estimate[first]) @ estimate[last]
                errors.append(np.linalg.norm((np.linalg.inv(result) @ truth)[:3, 3]) / length)
    return 100.0 * np.mean(errors)


def ate(reference, estimate):
    a, b = estimate[:, :3, 3], reference[:, :3, 3]
    u, _, vt = np.linalg.svd((b - b.mean(0)).T @ (a - a.mean(0)))
    rotation = u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt
    residual = (a - a.mean(0)) @ rotation.T - (b - b.mean(0))
    return np.sqrt((residual**2).sum(axis=1).mean())


def main():
    folder = Path(sys.argv[1])
    stamps, reference = load(folder / "reference.txt")
    node_stamps, node = load(folder / "node_3d_a.txt")
    _, repeat = load(folder / "node_3d_b.txt")
    scan_stamps, scan = load(folder / "node_2d.txt")
    scores = {}

    def score(name, times, poses, tolerance=1e-3):
        poses = pick(times, poses, stamps, tolerance)
        scores[name] = rpe(reference, poses), ate(reference, poses)
        print(f"{name:34s} {scores[name][0]:8.2f} {scores[name][1]:8.3f}")

    print(f"{'against the stand-in reference':34s} {'RPE [%]':>8s} {'ATE [m]':>8s}")
    score("Wheel odometry", *load(folder / "wheel.txt"))
    score("KISS-ICP", *load(folder / "kiss.txt"))
    score("WO + 3D KISS-ICP", *load(folder / "wo3d.txt"))
    score("WO + 2D KISS-ICP (own version)", *load(folder / "wo2d.txt"))
    score("Kinematic-ICP (authors' node)", node_stamps, node)
    score("Kinematic-ICP (2D laser)", scan_stamps, scan, 0.03)
    print("Kinematic-ICP library with correct scan times (docker/tools), by regularisation:")
    for beta in BETAS:
        score(f"  beta {beta}", *load(folder / f"kinematic_{beta}.txt"))

    closure = np.median(np.loadtxt(folder / "closure.txt"), axis=0)
    height = np.abs(node[:, 2, 3] - node[0, 2, 3]).max()
    tilt = np.arccos(np.clip(node[:, 2, 2], -1, 1)).max()
    apart = np.linalg.norm(node[-1, :3, 3] - repeat[-1, :3, 3])
    milliseconds = float((folder / "time_adaptive.txt").read_text())
    usable = closure[0] <= 0.05 and closure[1] <= 0.2
    main_rpe, main_ate = scores["Kinematic-ICP (authors' node)"]
    wheel_rpe, wheel_ate = scores["Wheel odometry"]
    others = [scores[k][0] for k in ("KISS-ICP", "WO + 3D KISS-ICP", "WO + 2D KISS-ICP (own version)")]
    checks = [
        (len(node) >= 1200, f"3D mode: {len(node)} of {SCANS_3D} scans have a pose"),
        (len(scan) >= 0.95 * SCANS_2D, f"2D mode: {len(scan)} of {SCANS_2D} scans have a pose"),
        (height < 1e-3 and tilt < 1e-3, f"planar motion: height change {height:.1e} m, tilt {tilt:.1e} rad"),
        (apart < 0.01, f"two runs end {apart:.1e} m apart"),
        (usable, f"reference: two-anchor difference {closure[0]:.3f} m, {closure[1]:.3f} deg (median)"),
        (usable and main_rpe <= RPE_LIMIT and main_ate <= ATE_LIMIT and main_rpe < wheel_rpe and main_ate < wheel_ate,
         f"RPE {main_rpe:.2f} % (limit {RPE_LIMIT}), ATE {main_ate:.3f} m (limit {ATE_LIMIT}); "
         f"wheel odometry {wheel_rpe:.2f} %, {wheel_ate:.3f} m"),
        (usable and main_rpe < min(others), f"RPE {main_rpe:.2f} % below the best KISS-ICP variant ({min(others):.2f} %)"),
        (milliseconds < 100.0, f"{milliseconds:.1f} ms per 3D scan with one thread"),
    ]
    for number, (passed, text) in enumerate(checks, 1):
        print(f"[demo] check {number} {'ok  ' if passed else 'FAIL'} {text}")
    passed = all(ok for ok, _ in checks)
    print(f"[demo] RESULT: {'PASS' if passed else 'FAIL'}")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
