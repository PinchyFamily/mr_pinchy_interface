#!/usr/bin/env python3
"""Compare /odometry/filtered against /mocap/mr_pinchy/pose recorded in a bag.

    eval_odom_vs_mocap <bag_dir> [--odom-topic T] [--mocap-topic T] [--align-sec S]
    eval_odom_vs_mocap <bag_dir> --odom-tum poses.txt     # e.g. rtabmap-export --poses --poses_format 10

The two frames differ by an unknown rigid transform, so the odometry is aligned to
mocap with a rigid (no scale) least-squares fit over the first `align_sec`
seconds; the position error after that shows the dead-reckoning drift. A second
fit over the whole trajectory shows the shape error. Pure offline script (rosbags).
"""
import argparse
from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore


def read_poses(bag: Path, odom_topic: str, mocap_topic: str):
    odom, mocap = [], []
    with AnyReader([bag], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as reader:
        conns = [c for c in reader.connections if c.topic in (odom_topic, mocap_topic)]
        for conn, ts, raw in reader.messages(connections=conns):
            msg = reader.deserialize(raw, conn.msgtype)
            pose = msg.pose.pose if conn.topic == odom_topic else msg.pose
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            row = (stamp, pose.position.x, pose.position.y, pose.position.z,
                   pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)
            (odom if conn.topic == odom_topic else mocap).append(row)
    return np.array(odom), np.array(mocap)


def read_tum(path: str) -> np.ndarray:
    """stamp x y z qx qy qz qw per line (rtabmap-export --poses_format 10)."""
    rows = [list(map(float, ln.split()[:8])) for ln in Path(path).read_text().splitlines()
            if ln.strip() and not ln.startswith("#")]
    return np.array(rows)


def rigid_fit(src: np.ndarray, dst: np.ndarray):
    """R, t minimizing |R src + t - dst| (Umeyama / Kabsch, no scale)."""
    mu_s, mu_d = src.mean(0), dst.mean(0)
    H = (src - mu_s).T @ (dst - mu_d)
    U, _, Vt = np.linalg.svd(H)
    S = np.diag([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ S @ U.T
    return R, mu_d - R @ mu_s


def yaw_of(q: np.ndarray) -> np.ndarray:
    x, y, z, w = q.T
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def yaw_of_matrix(R: np.ndarray) -> float:
    return float(np.arctan2(R[1, 0], R[0, 0]))


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("--odom-topic", default="/odometry/filtered")
    ap.add_argument("--mocap-topic", default="/mocap/mr_pinchy/pose")
    ap.add_argument("--align-sec", type=float, default=30.0)
    ap.add_argument("--odom-tum", help="use this TUM pose file instead of the odom topic")
    a = ap.parse_args()

    odom, mocap = read_poses(Path(a.bag), a.odom_topic, a.mocap_topic)
    if a.odom_tum:
        odom = read_tum(a.odom_tum)
    if len(odom) == 0 or len(mocap) == 0:
        raise SystemExit(f"missing data: odom={len(odom)} mocap={len(mocap)}")

    # Mocap sampled at the odometry stamps (both are bag time).
    t = odom[:, 0]
    inside = (t >= mocap[0, 0]) & (t <= mocap[-1, 0])
    odom, t = odom[inside], t[inside]
    p_odom = odom[:, 1:4]
    p_mocap = np.column_stack([np.interp(t, mocap[:, 0], mocap[:, k]) for k in (1, 2, 3)])
    yaw_mocap = np.interp(t, mocap[:, 0], np.unwrap(yaw_of(mocap[:, 4:8])))
    yaw_odom = np.unwrap(yaw_of(odom[:, 4:8]))
    rel = t - t[0]

    def report(label, mask):
        R, tr = rigid_fit(p_odom[mask], p_mocap[mask])
        err = np.linalg.norm((p_odom @ R.T + tr) - p_mocap, axis=1)
        yaw_err = wrap(yaw_odom + yaw_of_matrix(R) - yaw_mocap)
        yaw_err -= yaw_err[mask].mean()
        print(f"\n[{label}]")
        print(f"  position error  rmse={np.sqrt((err**2).mean()):.3f} m   "
              f"median={np.median(err):.3f}   max={err.max():.3f}   final={err[-1]:.3f}")
        print(f"  yaw error       rmse={np.degrees(np.sqrt((yaw_err**2).mean())):.2f} deg   "
              f"max={np.degrees(np.abs(yaw_err).max()):.2f}   final={np.degrees(yaw_err[-1]):.2f}")
        for frac in (0.25, 0.5, 0.75, 1.0):
            i = min(int(frac * (len(err) - 1)), len(err) - 1)
            print(f"    t={rel[i]:6.1f}s  pos err={err[i]:.3f} m  yaw err={np.degrees(yaw_err[i]):6.2f} deg")

    print(f"bag: {a.bag}\n  odom samples={len(odom)}  duration={rel[-1]:.1f}s  "
          f"mocap path length={np.linalg.norm(np.diff(p_mocap, axis=0), axis=1).sum():.1f} m")
    report(f"aligned on first {a.align_sec:.0f}s -> drift", rel <= a.align_sec)
    report("aligned on whole trajectory -> shape", np.ones(len(t), bool))


if __name__ == "__main__":
    main()
