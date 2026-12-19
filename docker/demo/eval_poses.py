#!/usr/bin/env python3
"""Compare a COLMAP images.txt with the ground-truth poses of the scene.

Estimated camera centres are aligned to the ground truth with a similarity
transform (Umeyama); prints the number of registered images, position RMSE
[m] and mean rotation error [deg] after alignment, as one key=value line.
"""

import argparse

import numpy as np


def read_images_txt(path):
    poses = {}
    with open(path) as f:
        lines = [ln for ln in f if not ln.startswith("#")]
    # images.txt alternates pose lines and (possibly empty) 2D point lines.
    for i in range(0, len(lines), 2):
        elems = lines[i].split()
        if len(elems) < 10:
            continue
        qw, qx, qy, qz, tx, ty, tz = map(float, elems[1:8])
        poses[elems[9]] = (quat_to_rotmat(qw, qx, qy, qz),
                           np.array([tx, ty, tz]))
    return poses


def quat_to_rotmat(w, x, y, z):
    n = np.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def umeyama(src, dst):
    mu_s, mu_d = src.mean(0), dst.mean(0)
    s_c, d_c = src - mu_s, dst - mu_d
    cov = d_c.T @ s_c / len(src)
    u, d, vt = np.linalg.svd(cov)
    sign = np.eye(3)
    if np.linalg.det(u) * np.linalg.det(vt) < 0:
        sign[2, 2] = -1
    rot = u @ sign @ vt
    scale = np.trace(np.diag(d) @ sign) / s_c.var(0).sum()
    trans = mu_d - scale * rot @ mu_s
    return scale, rot, trans


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("gt_images_txt")
    parser.add_argument("est_images_txt")
    parser.add_argument("--label", default="run")
    args = parser.parse_args()

    gt = read_images_txt(args.gt_images_txt)
    est = read_images_txt(args.est_images_txt)
    names = sorted(set(gt) & set(est))
    if len(names) < 3:
        print("[eval] %s registered=%d/%d rmse_m=nan rot_deg=nan"
              % (args.label, len(names), len(gt)))
        return
    c_gt = np.array([-gt[n][0].T @ gt[n][1] for n in names])
    c_est = np.array([-est[n][0].T @ est[n][1] for n in names])
    scale, rot, trans = umeyama(c_est, c_gt)
    c_al = (scale * (rot @ c_est.T)).T + trans
    rmse = np.sqrt(((c_al - c_gt) ** 2).sum(1).mean())
    rot_err = []
    for n in names:
        r_wc_est = rot @ est[n][0].T
        r_delta = gt[n][0] @ r_wc_est
        cos_a = np.clip((np.trace(r_delta) - 1.0) / 2.0, -1.0, 1.0)
        rot_err.append(np.degrees(np.arccos(cos_a)))
    print("[eval] %s registered=%d/%d rmse_m=%.5f rot_deg=%.4f"
          % (args.label, len(names), len(gt), rmse, float(np.mean(rot_err))))


if __name__ == "__main__":
    main()
