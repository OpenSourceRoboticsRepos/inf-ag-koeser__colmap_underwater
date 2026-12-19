# CLAUDE.md

## What this is

COLMAP Underwater (She, Seegräber, Nakath, Köser, "Refractive COLMAP: Refractive Structure-from-Motion
Revisited", IROS 2024): a fork of COLMAP 3.10-dev that adds refractive camera models for cameras in
underwater housings - **flat-port** (`FLATPORT`: interface normal, camera-to-interface distance, glass
thickness, n_air/n_glass/n_water) and **dome-port** (`DOMEPORT`: dome centre offset, radius, thickness,
indices) - and threads refraction through the whole SfM pipeline: refractive two-view geometry
(generalized relative pose with virtual cameras, GR6P / Hu / best-fit pinhole variants), refractive
absolute pose (generalized P3P), refractive triangulation and bundle adjustment, plus pose priors from
navigation data (Journal of Field Robotics 2023). The database and `cameras.txt/bin` formats carry the
refractive model and parameters, so they are **not** compatible with upstream COLMAP.

## Layout

- `src/colmap/sensor/models_refrac.{h,cc}` - refractive camera models (`CamFromImg` = refracted ray,
  `ImgFromCam` = iterative refractive projection); `models_refrac_test.cc`.
- `src/colmap/scene/camera.{h,cc}` - `Camera::refrac_model_id`, `refrac_params`, `CamFromImgRefrac`,
  `ImgFromCamRefrac`, `ComputeVirtuals` (per-point virtual pinhole cameras); `camera_test.cc`.
- `src/colmap/estimators/refrac_relative_pose.*`, `two_view_geometry.*` (refractive variants),
  `generalized_*` (GR6P, generalized absolute pose), `bundle_adjustment.*` (refractive cost functions,
  pose priors).
- `src/colmap/sfm/`, `src/colmap/controllers/` - `enable_refraction` in the incremental mapper, matchers and
  BA; `option_manager.cc` registers `ImageReader.camera_refrac_model/params`,
  `TwoViewGeometry.enable_refraction`, `Mapper.enable_refraction`, `Mapper.ba_refine_refrac_params`.
- `src/colmap/tools/` - `example_refrac` (README example), `eval_refrac_abs_pose`, `eval_refrac_rel_pose`
  (the paper's synthetic pose evaluations; parameters and output paths hard-coded in `main`, results also
  printed to the glog stream), `sel_imgs_by_pos`.
- `scripts/python/process_raw_nav.py` (navigation priors), the usual COLMAP scripts.
- `docker/Dockerfile` etc. - the upstream COLMAP docker files (they build `colmap/colmap`, not this fork).

## Build / run (upstream)

Same as COLMAP (https://colmap.github.io/install.html):

```bash
cmake -S . -B build -GNinja [-DCUDA_ENABLED=OFF] [-DGUI_ENABLED=OFF] [-DTESTS_ENABLED=ON]
cmake --build build
colmap feature_extractor ... --ImageReader.camera_refrac_model FLATPORT \
    --ImageReader.camera_refrac_params nx,ny,nz,d_int,thick,1.0,1.52,1.334
colmap exhaustive_matcher ... --TwoViewGeometry.enable_refraction 1
colmap mapper ... --Mapper.enable_refraction 1
```

## Docker (replication)

- `docker/Dockerfile.demo` (`ubuntu:22.04`, apt Ceres 2.0 / Boost 1.74 / CGAL): builds the fork from the
  checkout with `CUDA_ENABLED=OFF GUI_ENABLED=OFF OPENGL_ENABLED=OFF TESTS_ENABLED=ON`, `-j3`, only the
  targets `colmap`, `example_refrac`, `eval_refrac_{abs,rel}_pose`, `colmap_sensor_models_refrac_test`,
  `colmap_scene_camera_test`; binaries in `/opt/colmap_underwater/bin`; runs as user `colmap`.
- `docker/demo/run_demo.sh` (default CMD): gtest refractive model tests, `example_refrac` round trip, the
  two synthetic pose evaluations (time-boxed by `EVAL_TIMEOUT`, default 240 s each), then refractive SfM on
  a synthetic flat-port survey versus standard SfM (pinhole with fixed in-air intrinsics, and OPENCV with
  self-calibration), all compared with ground-truth poses; prints `[demo] RESULT: PASS|FAIL`.
  Env: `DEMO_OUT` (keep outputs), `EVAL_TIMEOUT`, `RMSE_MAX` (default 0.02 m), `THREADS` (default 3).
- `docker/demo/make_refrac_scene.py` - renders 24 images (800x600) of a textured, undulating seafloor seen
  through a flat port (same ray model as `FlatPort::CamFromImg`), writes `gt_images.txt` and `camera.txt`.
- `docker/demo/eval_poses.py` - Umeyama Sim(3) alignment of camera centres, position RMSE and rotation error.

```bash
docker build -f docker/Dockerfile.demo -t osrr/inf-ag-koeser__colmap_underwater:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/inf-ag-koeser__colmap_underwater:demo
docker run --rm -e DEMO_OUT=/out -v "$PWD/out:/out" --user "$(id -u)" \
    osrr/inf-ag-koeser__colmap_underwater:demo                     # keep databases/models
```

No real underwater dataset is public for the paper (its 5740-image seafloor survey and photo-realistic
renders are not released), so the demo data is synthetic.
