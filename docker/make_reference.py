"""Make a stand-in reference trajectory from the 3D scans. This is NOT ground truth.

usage: make_reference.py <folder with scans.bin> <initial trajectory in TUM format>
Every scan is registered (GICP, small_gicp) directly to fixed anchor scans, so errors do not add up along the path.
The anchors are registered to each other (all pairs) and adjusted together. Each scan is registered to its two
nearest anchors on its own; the difference of the two poses (written to closure.txt) shows how good the reference is.
"""
import sys
from pathlib import Path

import numpy as np
import small_gicp
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

ANCHOR_DISTANCE = 8.0
MAX_CORRESPONDENCE = 1.0
VOXEL = 0.25


def to_matrix(v):
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_quat(v[3:7]).as_matrix()
    matrix[:3, 3] = v[:3]
    return matrix


def read_scans(path):
    with open(path, "rb") as file:
        extrinsic = to_matrix(np.fromfile(file, "<f8", 7))
        np.fromfile(file, "<f8", 7)
        scans = []
        while True:
            head = np.fromfile(file, "<f8", 8)
            if len(head) < 8:
                return extrinsic, scans
            count = int(np.fromfile(file, "<u4", 1)[0])
            points = np.fromfile(file, "<f4", 4 * count).reshape(-1, 4).astype(float)
            scans.append((head[0], prepare(points, to_matrix(head[1:]), extrinsic)))


def prepare(points, wheel_delta, extrinsic):
    """Deskew to the end of the scan with the wheel motion, crop, downsample, estimate covariances."""
    motion = np.linalg.inv(extrinsic) @ wheel_delta @ extrinsic
    part = points[:, 3:4] - 1.0
    rotation = Rotation.from_rotvec(part * Rotation.from_matrix(motion[:3, :3]).as_rotvec())
    xyz = rotation.apply(points[:, :3]) + part * motion[:3, 3]
    distance = np.linalg.norm(xyz, axis=1)
    xyz = xyz[(distance > 1.5) & (distance < 100.0)]
    return small_gicp.preprocess_points(xyz, downsampling_resolution=VOXEL, num_threads=2)


def register(target, source, guess):
    result = small_gicp.align(
        target[0], source[0], target[1], guess,
        registration_type="GICP", max_correspondence_distance=MAX_CORRESPONDENCE, num_threads=2, max_iterations=60,
    )
    return result.T_target_source, result.num_inliers / source[0].size()


def difference(a, b):
    delta = np.linalg.inv(a) @ b
    return np.linalg.norm(delta[:3, 3]), np.degrees(Rotation.from_matrix(delta[:3, :3]).magnitude())


def adjust(anchors, pairs):
    """Least squares over all anchor pairs; the first anchor is fixed."""

    def unpack(x):
        poses = [anchors[0]]
        for v, start in zip(x.reshape(-1, 6), anchors[1:]):
            step = np.eye(4)
            step[:3, :3] = Rotation.from_rotvec(v[3:]).as_matrix()
            step[:3, 3] = v[:3]
            poses.append(start @ step)
        return poses

    def residuals(x):
        poses, out = unpack(x), []
        for (i, j), measured in pairs.items():
            delta = np.linalg.inv(measured) @ np.linalg.inv(poses[i]) @ poses[j]
            out += [delta[:3, 3], 10.0 * Rotation.from_matrix(delta[:3, :3]).as_rotvec()]
        return np.concatenate(out)

    solution = least_squares(residuals, np.zeros(6 * (len(anchors) - 1)), loss="huber", f_scale=0.05)
    return unpack(solution.x)


def main():
    folder = Path(sys.argv[1])
    initial = np.loadtxt(sys.argv[2])
    extrinsic, scans = read_scans(folder / "scans.bin")
    scans = scans[: len(initial)]
    guess = [to_matrix(row[1:]) @ extrinsic for row in initial]
    index = [0]
    for i, pose in enumerate(guess):
        if np.linalg.norm(pose[:3, 3] - guess[index[-1]][:3, 3]) > ANCHOR_DISTANCE:
            index.append(i)
    pairs, overlaps = {}, []
    for a, i in enumerate(index):
        for b in range(a + 1, len(index)):
            j = index[b]
            pose, overlap = register(scans[i][1], scans[j][1], np.linalg.inv(guess[i]) @ guess[j])
            pairs[a, b] = pose
            overlaps.append(overlap)
    anchors = adjust([guess[i] for i in index], pairs)
    errors = np.array([difference(np.linalg.inv(anchors[a]) @ anchors[b], m) for (a, b), m in pairs.items()])
    print(f"{len(index)} anchors, {len(pairs)} pairs, inliers {min(overlaps):.2f} to {max(overlaps):.2f}")
    print(f"anchor pairs after adjustment: median {np.median(errors[:, 0]):.3f} m {np.median(errors[:, 1]):.3f} deg, "
          f"largest {errors[:, 0].max():.3f} m {errors[:, 1].max():.3f} deg")
    lines, closure = [], []
    places = np.array([a[:3, 3] for a in anchors])
    for (stamp, scan), start in zip(scans, guess):
        nearest = np.argsort(np.linalg.norm(places - start[:3, 3], axis=1))[:2]
        first, second = (
            anchors[k] @ register(scans[index[k]][1], scan, np.linalg.inv(anchors[k]) @ start)[0] for k in nearest
        )
        closure.append(difference(first, second))
        base = first @ np.linalg.inv(extrinsic)
        lines.append(np.r_[stamp, base[:3, 3], Rotation.from_matrix(base[:3, :3]).as_quat()])
    np.savetxt(folder / "reference.txt", np.array(lines), fmt="%.6f" + " %.9f" * 7)
    np.savetxt(folder / "closure.txt", np.array(closure), fmt="%.5f")
    middle, high = np.median(closure, axis=0), np.percentile(closure, 95, axis=0)
    print(f"two-anchor difference: median {middle[0]:.3f} m {middle[1]:.3f} deg, 95 % {high[0]:.3f} m {high[1]:.3f} deg")


if __name__ == "__main__":
    main()
