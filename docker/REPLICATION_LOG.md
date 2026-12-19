---
venue: IROS
year: 2024
repo: inf-ag-koeser__colmap_underwater
url: https://cau-git.rz.uni-kiel.de/inf-ag-koeser/colmap_underwater
commit: 5b73ae1
paper: "Refractive COLMAP: Refractive Structure-from-Motion Revisited"
languages: C++, C, Python
ros: none
upstream_docker: Dockerfile not used (it clones and builds upstream colmap/colmap main on a CUDA image, not this fork)
replication_files: CLAUDE.md, docker/Dockerfile.demo, docker/demo/run_demo.sh, docker/demo/make_refrac_scene.py, docker/demo/eval_poses.py
base_image: ubuntu:22.04
gpu_required: "no"
data: synthetic (24 rendered 800x600 flat-port seafloor images, generated at run time)
demo: refractive model gtests, example_refrac round trip, the paper's synthetic abs/rel pose evaluations (time-boxed), refractive vs standard SfM on a synthetic flat-port survey with GT poses
run_command: docker build -f docker/Dockerfile.demo -t osrr/inf-ag-koeser__colmap_underwater:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/inf-ag-koeser__colmap_underwater:demo
result: partial
result_detail: "CPU only; gtests 4+21 passed; example_refrac round trip 0 px; synthetic flat-port survey (24 imgs): refractive SfM 24/24 registered, camera RMSE 0.53 mm / 0.018 deg vs 98 mm / 13.8 deg (pinhole, in-air intrinsics) and 10.5 mm / 0.61 deg (OPENCV self-calibrated); no real underwater data (paper data not released)"
fixes: own CPU Dockerfile building the fork (CUDA/GUI/OpenGL off, -j3, only needed targets); eval tools have hard-coded /home/mshe output paths and fixed params, so their glog output is used and they are time-boxed; synthetic refractive scene renderer written because no public dataset
image_size: 1.7 GB
build_minutes: 7
work_minutes: 75
date: "2026-12-19"
---

## Summary

COLMAP Underwater (a COLMAP 3.10-dev fork) builds CPU-only on Ubuntu 22.04 with apt dependencies and no
source changes. The demo runs the refractive camera-model unit tests, the README example, the paper's two
synthetic pose-estimation evaluations (time-boxed), and a full refractive SfM pipeline (SIFT extraction,
exhaustive matching with refractive two-view geometry, incremental mapper with refractive BA) on a
synthetic flat-port seafloor survey rendered with the same ray model. Refractive SfM recovers the
ground-truth camera trajectory to 0.53 mm RMSE, 20x better than self-calibrated standard COLMAP and
185x better than standard COLMAP with the in-air intrinsics. This matches the paper's qualitative claim.
The result is `partial` because no real underwater data was used: the paper's 5740-image seafloor dataset
and its photo-realistic renders are not public, and the paper's tables were not reproduced.

## Repository

- Fork of COLMAP with `FLATPORT` / `DOMEPORT` refractive camera models
  (`src/colmap/sensor/models_refrac.*`), refraction in `Camera`, refractive relative pose (GR6P, Hu,
  best-fit pinhole), generalized absolute pose, refractive BA, and pose priors from navigation data.
- New CLI options: `ImageReader.camera_refrac_model/params`, `TwoViewGeometry.enable_refraction`,
  `Mapper.enable_refraction`, `Mapper.ba_refine_refrac_params`.
- Tools: `example_refrac`, `eval_refrac_abs_pose`, `eval_refrac_rel_pose` (parameters hard-coded in
  `main`: dome port, 200 points, 70 % inliers, 1000 / 200 trials per noise level; they write results to
  `/home/mshe/...` paths that do not exist, so only the glog lines are kept), `sel_imgs_by_pos`.
- Tests: `models_refrac_test`, refraction cases in `camera_test`.
- `docker/Dockerfile` is the upstream COLMAP one: it `git clone`s `github.com/colmap/colmap` main on
  `nvidia/cuda:12.3.1-devel` and so does not build this fork.

## Steps

1. Read README, CMake options, tools and the refractive model code. The README says the build is the
   same as COLMAP. The upstream Dockerfile builds the original COLMAP, not this fork, and needs a CUDA
   base. It was left untouched and not built: building it would not test this repository, and the host
   GPU was unavailable for this run.
2. The host GPU had failed (`nvidia-smi`: no devices), so everything ran CPU-only:
   `-e NVIDIA_VISIBLE_DEVICES=void`, never `--gpus`, `--cpus=3` for every container, and a build with
   `cmake --build -j 3` (`BUILD_JOBS=3`).
3. Wrote `docker/Dockerfile.demo` (`ubuntu:22.04`, apt boost/eigen/flann/freeimage/metis/glog/gflags/
   gtest/sqlite/glew/cgal/ceres 2.0/lz4, plus python3-numpy/opencv for the demo). It configures with
   `CUDA_ENABLED=OFF GUI_ENABLED=OFF OPENGL_ENABLED=OFF TESTS_ENABLED=ON` and builds only `colmap`,
   the three refractive tools and the two refraction test binaries. Only `CMakeLists.txt`, `cmake/` and
   `src/` are copied before the compile layer, so edits in `docker/` do not trigger a rebuild. The image
   runs as the non-root user `colmap`. It built on the first try with no source patches: apt about
   1.8 min, compile about 4.7 min.
4. Data: no freely downloadable underwater dataset with a housing calibration was found for the paper.
   The paper's seafloor survey and renders are not released, and other public underwater sets need a
   login or lack refractive parameters. So I wrote `docker/demo/make_refrac_scene.py`. It renders 24
   images (3-strip lawnmower survey, about 2 m altitude, 4 deg attitude noise) of a procedurally
   textured, undulating seafloor through a flat port. The port has normal (0.08, -0.05, 1) normalised,
   d_int = 5 cm, glass 2 cm, n = 1.0 / 1.52 / 1.334, and the camera is a pinhole with f = 600 px. Each
   ray follows the same steps as `FlatPort::CamFromImg` (pinhole ray, plane intersections, Snell at
   both interfaces), then hits the height field; rendering uses 2x supersampling. The script also writes
   GT poses as `images.txt`.
5. Wrote `docker/demo/eval_poses.py`: Umeyama Sim(3) alignment of camera centres to GT, then position
   RMSE and mean rotation error.
6. Wrote `docker/demo/run_demo.sh`. It runs the gtests, the `example_refrac` round trip, and the two
   eval tools under `timeout` (`EVAL_TIMEOUT`, default 240 s each). It then runs three SfM pipelines on
   the synthetic scene:
   - A: refractive, known FLATPORT parameters, `enable_refraction=1`, intrinsics fixed.
   - B: standard, PINHOLE with in-air intrinsics fixed.
   - C: standard, OPENCV with focal length and distortion self-calibrated.

   PASS requires all tests passing, round-trip error < 1e-3 px, all images registered in A, A RMSE
   < 2 cm, and A RMSE < B RMSE. The thresholds were set before the first run and not tuned afterwards.
7. The first run passed (about 10 min in total on 3 CPUs). pyflakes reports nothing for the Python
   scripts.

## Result

```
[demo] colmap_sensor_models_refrac_test: [  PASSED  ] 4 tests.
[demo] colmap_scene_camera_test: [  PASSED  ] 21 tests.
[demo]    Original 2D point: 571.469 415.248
[demo]   Projected 2D point: 571.469 415.248
[demo] example_refrac round-trip error: 0.000000 px
[demo] eval_refrac_abs_pose (dome port, 200 points, 70% inliers; 240 s box)
[demo]   Noise level: 0
[demo]   Pose error non-refrac: Rotation: 4.21556e-05 +/- 0.000447504 -- Position: 0.00550173 +/- 0.0665114 ...
[demo]   Pose error     refrac: Rotation: 0.000126255 +/- 0.00395197 -- Position: 0.00373325 +/- 0.115175 ...
...
[demo]   Noise level: 2
[demo]   Pose error non-refrac: Rotation: 0.0420758 +/- 0.0372033 -- Position: 2.58925 +/- 1.27594 ...
[demo]   Pose error     refrac: Rotation: 0.116495 +/- 0.0609141 -- Position: 3.59452 +/- 1.9019 ...
[demo] eval_refrac_rel_pose (dome port, 200 points, 70% inliers; 240 s box)
[demo]   Noise level: 0
[demo]   Evaluating Method: -1
[demo]   Relative pose error : Rotation: 0.0371595 +/- 0.101589 -- Angular: 0.0217183 +/- 0.054986 ...
[demo]   Evaluating Method: 0
[demo]   Relative pose error : Rotation: 2.64268e-05 +/- 0.000242318 -- Angular: 0.000261224 +/- 0.0032609 ...
[demo]   Evaluating Method: 2
[scene] rendered 24 images into /out/scene/images
[demo] SfM A: refractive (FLATPORT known, enable_refraction=1)
[eval] refractive registered=24/24 rmse_m=0.00053 rot_deg=0.0177
[demo] SfM B: standard, in-air PINHOLE intrinsics fixed
[eval] pinhole_fixed registered=24/24 rmse_m=0.09801 rot_deg=13.8213
[demo] SfM C: standard, OPENCV intrinsics self-calibrated
[eval] opencv_selfcalib registered=24/24 rmse_m=0.01045 rot_deg=0.6126
[demo] summary: refractive rmse=0.00053 m (24/24 images), pinhole-fixed rmse=0.09801 m, opencv-selfcalib rmse=0.01045 m
[demo] RESULT: PASS
```

Models:

| Run | Points | Mean track length |
|---|---|---|
| refractive | 8975 | 4.82 |
| pinhole_fixed | 9067 | 4.52 |
| opencv_selfcalib | 8981 | 4.82 |

The self-calibrated OPENCV run converged to f = 797.7 / 795.4 px (about 600 x 1.33, the water-induced
focal scaling) with k1 = 0.38, k2 = 0.21. Most of the refraction is absorbed this way, but 1 cm of
systematic trajectory error remains, while the refractive model leaves 0.5 mm.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/inf-ag-koeser__colmap_underwater.git
cd inf-ag-koeser__colmap_underwater
docker build -f docker/Dockerfile.demo -t osrr/inf-ag-koeser__colmap_underwater:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/inf-ag-koeser__colmap_underwater:demo
# keep outputs (databases, sparse models, rendered images):
mkdir -p out && chmod 777 out
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e DEMO_OUT=/out -v "$PWD/out:/out" \
    osrr/inf-ag-koeser__colmap_underwater:demo
# skip the slow synthetic pose evaluations: -e EVAL_TIMEOUT=0
```

## Limitations / notes

- **Synthetic data only.** The scene renderer is my own. It uses the same flat-port ray model as the
  code, so the SfM comparison checks that the pipeline is self-consistent and that refraction modelling
  helps; it does not validate against real imagery. The paper's real dataset (5740 flat-port seafloor
  images) and photo-realistic renders are not released, so its tables were not reproduced.
- The eval tools hard-code their configuration (dome port, decentring up to 1-3 cm) and output paths
  (`/home/mshe/...`; the `ofstream` silently fails, so only the logged numbers are available). Their
  `main` returns `true`, so the process exit status is 1 even on success.
- `eval_refrac_abs_pose` completes all 8 noise levels in about 25 s. There, the generalized (refractive)
  solver is slightly noisier than standard P3P run on the equivalent non-refractive data; this compares
  solver noise sensitivity, not refraction bias. `eval_refrac_rel_pose` is slow on CPU: Hu's method takes
  about 3 min per noise level, so the 240 s box covers only noise level 0 (methods -1 and 0). Raise
  `EVAL_TIMEOUT` to see more.
- Dome-port SfM, navigation pose priors (`process_raw_nav.py`, `sel_imgs_by_pos`) and refinement of
  refractive parameters (`ba_refine_refrac_params`) were not exercised.
- Runs on CPU only (the host GPU had failed). A CUDA build would only speed up SIFT/dense MVS; the
  refractive code is CPU code.
- The upstream `docker/Dockerfile` builds upstream COLMAP rather than this fork. Upstream should either
  copy the local source or clone this repository.

## Reviewer note (main session, 2026-12-19)
Verified against run1.log: lines 2-3 (gtests 4 and 21 passed), 43/45/47 (refractive 24/24 at 0.53 mm / 0.018 deg, pinhole-fixed 98 mm / 13.8 deg, OPENCV self-calibrated 10.5 mm / 0.61 deg), 49 `[demo] RESULT: PASS`. The upstream `docker/Dockerfile` (FROM nvidia/cuda, line 41 `git clone https://github.com/colmap/colmap.git`) builds stock COLMAP, not this fork, which confirms why it was not used. The eval tools' hard-coded output dirs are at `eval_refrac_abs_pose.cc:340` and `eval_refrac_rel_pose.cc:475` (`/home/mshe/...`). Partial stands: synthetic scene rendered with the code's own flat-port ray model (a self-consistency check, not a real-image validation); the paper's tables and real survey were not reproduced.
