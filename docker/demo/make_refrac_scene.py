#!/usr/bin/env python3
"""Render a small synthetic underwater survey seen through a flat-port housing.

A textured, gently undulating seafloor is observed by a downward-looking
pinhole camera inside a flat-port housing (air -> glass -> water). Every pixel
is back-projected exactly like colmap::FlatPort::CamFromImg (pinhole ray,
refraction at the inner and outer interface planes) and intersected with the
seafloor, so the images follow the refractive camera model of the paper.

Outputs (in OUT_DIR):
  images/img_XXX.png       rendered images
  gt_images.txt            COLMAP-style images.txt with ground-truth poses
  camera.txt               PINHOLE and FLATPORT parameters used for rendering
"""

import argparse
import os

import cv2
import numpy as np

WIDTH, HEIGHT = 800, 600
FOCAL = 600.0
CX, CY = WIDTH / 2.0, HEIGHT / 2.0
# Flat-port: unit interface normal, camera-to-interface distance [m],
# glass thickness [m], refractive indices of air, glass, water.
NORMAL = np.array([0.08, -0.05, 1.0])
NORMAL = NORMAL / np.linalg.norm(NORMAL)
INT_DIST = 0.05
INT_THICK = 0.02
N_AIR, N_GLASS, N_WATER = 1.0, 1.52, 1.334

# Texture covers this world rectangle (metres) at TEX_RES metres per texel.
X_MIN, X_MAX, Y_MIN, Y_MAX = -1.8, 4.6, -1.8, 3.4
TEX_RES = 0.002


def seafloor_height(x, y):
    return (0.20 * np.sin(1.3 * x) * np.cos(1.1 * y)
            + 0.15 * np.exp(-((x - 1.5) ** 2 + (y - 0.8) ** 2) / 0.3))


def make_texture(rng):
    h = int(round((Y_MAX - Y_MIN) / TEX_RES))
    w = int(round((X_MAX - X_MIN) / TEX_RES))
    tex = np.zeros((h, w), np.float32)
    # Multi-scale value noise (sand / sediment).
    for cell, amp in ((256, 0.35), (64, 0.25), (16, 0.2), (4, 0.12)):
        small = rng.random((h // cell + 2, w // cell + 2)).astype(np.float32)
        tex += amp * cv2.resize(small, (w, h), interpolation=cv2.INTER_CUBIC)
    # Pebbles and shells: random ellipses of varying brightness.
    for _ in range(9000):
        c = (int(rng.integers(0, w)), int(rng.integers(0, h)))
        axes = (int(rng.integers(3, 18)), int(rng.integers(3, 18)))
        cv2.ellipse(tex, c, axes, float(rng.uniform(0, 180)), 0, 360,
                    float(rng.uniform(0.0, 1.4)), -1, cv2.LINE_AA)
    tex = cv2.GaussianBlur(tex, (0, 0), 1.0)
    tex -= tex.min()
    tex /= tex.max()
    return tex


def refract(d, n, n1, n2):
    """Snell refraction of unit directions d (N,3) at a plane with normal n."""
    r = n1 / n2
    cos_i = d @ n
    sin_t2 = r * r * (1.0 - cos_i ** 2)
    cos_t = np.sqrt(np.clip(1.0 - sin_t2, 0.0, None))
    t = r * d + (cos_t - r * cos_i)[:, None] * n[None, :]
    return t / np.linalg.norm(t, axis=1, keepdims=True)


def flatport_rays(u, v):
    """Back-project pixels to rays in water (camera frame), cf. FlatPort."""
    d = np.stack([(u - CX) / FOCAL, (v - CY) / FOCAL, np.ones_like(u)], 1)
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    t = INT_DIST / (d @ NORMAL)
    ori = t[:, None] * d
    d = refract(d, NORMAL, N_AIR, N_GLASS)
    t = (INT_DIST + INT_THICK - ori @ NORMAL) / (d @ NORMAL)
    ori = ori + t[:, None] * d
    d = refract(d, NORMAL, N_GLASS, N_WATER)
    return ori, d


def rot_xyz(rx, ry, rz):
    cx, sx, cy, sy, cz, sz = (np.cos(rx), np.sin(rx), np.cos(ry), np.sin(ry),
                              np.cos(rz), np.sin(rz))
    rx_m = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    ry_m = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    rz_m = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return rz_m @ ry_m @ rx_m


def rotmat_to_quat(r):
    w = np.sqrt(max(0.0, 1.0 + r[0, 0] + r[1, 1] + r[2, 2])) / 2.0
    x = np.sqrt(max(0.0, 1.0 + r[0, 0] - r[1, 1] - r[2, 2])) / 2.0
    y = np.sqrt(max(0.0, 1.0 - r[0, 0] + r[1, 1] - r[2, 2])) / 2.0
    z = np.sqrt(max(0.0, 1.0 - r[0, 0] - r[1, 1] + r[2, 2])) / 2.0
    x = np.copysign(x, r[2, 1] - r[1, 2])
    y = np.copysign(y, r[0, 2] - r[2, 0])
    z = np.copysign(z, r[1, 0] - r[0, 1])
    return np.array([w, x, y, z])


def render(tex, r_wc, centre, ss=2):
    us, vs = np.meshgrid((np.arange(WIDTH * ss) + 0.5) / ss,
                         (np.arange(HEIGHT * ss) + 0.5) / ss)
    ori_c, dir_c = flatport_rays(us.ravel(), vs.ravel())
    ori = ori_c @ r_wc.T + centre
    dirs = dir_c @ r_wc.T
    # Ray / height-field intersection by fixed-point iteration.
    lam = (0.0 - ori[:, 2]) / dirs[:, 2]
    for _ in range(30):
        p = ori + lam[:, None] * dirs
        lam = (seafloor_height(p[:, 0], p[:, 1]) - ori[:, 2]) / dirs[:, 2]
    p = ori + lam[:, None] * dirs
    map_x = ((p[:, 0] - X_MIN) / TEX_RES).reshape(us.shape).astype(np.float32)
    map_y = ((p[:, 1] - Y_MIN) / TEX_RES).reshape(us.shape).astype(np.float32)
    img = cv2.remap(tex, map_x, map_y, cv2.INTER_LINEAR,
                    borderMode=cv2.BORDER_CONSTANT, borderValue=0.0)
    # Simple underwater look: attenuation with range, blue-green cast.
    rng_m = np.linalg.norm(p - centre, axis=1).reshape(us.shape)
    img = img * np.exp(-0.15 * (rng_m - 2.0)).astype(np.float32)
    img = cv2.resize(img, (WIDTH, HEIGHT), interpolation=cv2.INTER_AREA)
    img8 = np.clip(img * 220.0 + 15.0, 0, 255).astype(np.uint8)
    bgr = np.stack([img8, (img8 * 0.85).astype(np.uint8),
                    (img8 * 0.45).astype(np.uint8)], axis=2)
    return bgr


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out_dir")
    parser.add_argument("--seed", type=int, default=7)
    args = parser.parse_args()

    rng = np.random.default_rng(args.seed)
    img_dir = os.path.join(args.out_dir, "images")
    os.makedirs(img_dir, exist_ok=True)
    tex = make_texture(rng)

    # Lawnmower survey: 3 strips x 8 images, ~2 m altitude.
    base = np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1]], float)  # looking down
    lines = []
    idx = 0
    for strip in range(3):
        xs = np.arange(8) * 0.35
        if strip % 2:
            xs = xs[::-1]
        for x in xs:
            idx += 1
            centre = np.array([x + rng.normal(0, 0.02),
                               strip * 0.8 + rng.normal(0, 0.02),
                               2.0 + rng.normal(0, 0.08)])
            r_wc = rot_xyz(*rng.normal(0, np.deg2rad(4.0), 3)) @ base
            img = render(tex, r_wc, centre)
            name = "img_%03d.png" % idx
            cv2.imwrite(os.path.join(img_dir, name), img)
            r_cw = r_wc.T
            t_cw = -r_cw @ centre
            q = rotmat_to_quat(r_cw)
            lines.append("%d %s %s 1 %s\n\n" % (
                idx, " ".join("%.12f" % v for v in q),
                " ".join("%.12f" % v for v in t_cw), name))

    with open(os.path.join(args.out_dir, "gt_images.txt"), "w") as f:
        f.write("# IMAGE_ID QW QX QY QZ TX TY TZ CAMERA_ID NAME\n")
        f.writelines(lines)
    params = "%.6f,%.6f,%.6f,%.6f" % (FOCAL, FOCAL, CX, CY)
    refrac = ",".join("%.9f" % v for v in (*NORMAL, INT_DIST, INT_THICK,
                                           N_AIR, N_GLASS, N_WATER))
    with open(os.path.join(args.out_dir, "camera.txt"), "w") as f:
        f.write("PINHOLE %d %d %s\nFLATPORT %s\n" % (WIDTH, HEIGHT, params,
                                                    refrac))
    print("[scene] rendered %d images into %s" % (idx, img_dir))
    print("[scene] PINHOLE %s FLATPORT %s" % (params, refrac))


if __name__ == "__main__":
    main()
