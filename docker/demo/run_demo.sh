#!/usr/bin/env bash
# Headless demo of COLMAP Underwater (Refractive COLMAP, IROS 2024), CPU only.
#   1. gtest unit tests of the refractive camera models
#   2. example_refrac: refractive back-projection / projection round trip
#   3. the paper's synthetic absolute / relative pose evaluations
#      (time-boxed by EVAL_TIMEOUT seconds each; 0 skips them)
#   4. refractive SfM on a synthetic flat-port survey (24 images) versus
#      standard SfM, both compared with the ground-truth camera poses
# Prints "[demo] RESULT: PASS" or "[demo] RESULT: FAIL".
set -u

DEMO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OUT="${DEMO_OUT:-$(mktemp -d)}"
EVAL_TIMEOUT="${EVAL_TIMEOUT:-240}"
RMSE_MAX="${RMSE_MAX:-0.02}"
THREADS="${THREADS:-3}"
mkdir -p "${OUT}"
echo "[demo] output directory: ${OUT}"
ok=1

# ---------------------------------------------------------------- 1. tests
for t in colmap_sensor_models_refrac_test colmap_scene_camera_test; do
  if "${t}" > "${OUT}/${t}.log" 2>&1; then
    echo "[demo] ${t}: $(grep -E '^\[  PASSED  \]' "${OUT}/${t}.log")"
  else
    echo "[demo] ${t}: FAILED"; tail -n 20 "${OUT}/${t}.log"; ok=0
  fi
done

# ------------------------------------------------------- 2. example_refrac
example_refrac > "${OUT}/example_refrac.log" 2>&1
grep -E "ray origin|2D point" "${OUT}/example_refrac.log" | sed 's/^.*\] /[demo]   /'
roundtrip=$(awk '/Original 2D point/{ox=$(NF-1); oy=$NF}
                 /Projected 2D point/{px=$(NF-1); py=$NF}
                 END{d=sqrt((ox-px)^2+(oy-py)^2); printf "%.6f", d}' \
            "${OUT}/example_refrac.log")
echo "[demo] example_refrac round-trip error: ${roundtrip} px"
if ! awk -v d="${roundtrip}" 'BEGIN{exit !(d < 1e-3)}'; then ok=0; fi

# ---------------------------------------- 3. synthetic pose evaluations
if [ "${EVAL_TIMEOUT}" -gt 0 ]; then
  for t in eval_refrac_abs_pose eval_refrac_rel_pose; do
    echo "[demo] ${t} (dome port, 200 points, 70% inliers; ${EVAL_TIMEOUT} s box)"
    timeout "${EVAL_TIMEOUT}" "${t}" > "${OUT}/${t}.log" 2>&1
    grep -E "Noise level|Pose error|Relative pose error|Evaluating Method" \
      "${OUT}/${t}.log" | sed 's/^.*\] /[demo]   /'
  done
fi

# ------------------------------------------------- 4. refractive SfM
SCENE="${OUT}/scene"
python3 -I "${DEMO_DIR}/make_refrac_scene.py" "${SCENE}" || ok=0
PIN_PARAMS=$(awk '/^PINHOLE/{print $4}' "${SCENE}/camera.txt")
REFRAC_PARAMS=$(awk '/^FLATPORT/{print $2}' "${SCENE}/camera.txt")

run_sfm() {  # label camera_model camera_params refrac_model refraction refine
  local label=$1 model=$2 params=$3 rmodel=$4 refr=$5 refine=$6
  local ws="${OUT}/${label}"
  mkdir -p "${ws}/sparse" "${ws}/txt"
  local refrac_args=(--ImageReader.camera_refrac_model "${rmodel}")
  if [ "${rmodel}" != "NONE" ]; then
    refrac_args+=(--ImageReader.camera_refrac_params "${REFRAC_PARAMS}")
  fi
  {
    colmap feature_extractor --database_path "${ws}/db.db" \
      --image_path "${SCENE}/images" --ImageReader.single_camera 1 \
      --ImageReader.camera_model "${model}" \
      --ImageReader.camera_params "${params}" "${refrac_args[@]}" \
      --SiftExtraction.use_gpu 0 --SiftExtraction.num_threads "${THREADS}" &&
    colmap exhaustive_matcher --database_path "${ws}/db.db" \
      --SiftMatching.use_gpu 0 --SiftMatching.num_threads "${THREADS}" \
      --TwoViewGeometry.enable_refraction "${refr}" &&
    colmap mapper --database_path "${ws}/db.db" \
      --image_path "${SCENE}/images" --output_path "${ws}/sparse" \
      --Mapper.num_threads "${THREADS}" \
      --Mapper.enable_refraction "${refr}" \
      --Mapper.ba_refine_focal_length "${refine}" \
      --Mapper.ba_refine_extra_params "${refine}" \
      --Mapper.ba_refine_principal_point 0 \
      --Mapper.ba_refine_refrac_params 0 &&
    colmap model_converter --input_path "${ws}/sparse/0" \
      --output_path "${ws}/txt" --output_type TXT
  } > "${ws}/colmap.log" 2>&1 || { echo "[demo] ${label}: colmap failed"; \
                                   tail -n 15 "${ws}/colmap.log"; return 1; }
  python3 -I "${DEMO_DIR}/eval_poses.py" --label "${label}" \
    "${SCENE}/gt_images.txt" "${ws}/txt/images.txt" | tee "${ws}/eval.txt"
}

echo "[demo] SfM A: refractive (FLATPORT known, enable_refraction=1)"
run_sfm refractive PINHOLE "${PIN_PARAMS}" FLATPORT 1 0 || ok=0
echo "[demo] SfM B: standard, in-air PINHOLE intrinsics fixed"
run_sfm pinhole_fixed PINHOLE "${PIN_PARAMS}" NONE 0 0 || ok=0
echo "[demo] SfM C: standard, OPENCV intrinsics self-calibrated"
run_sfm opencv_selfcalib OPENCV "${PIN_PARAMS},0,0,0,0" NONE 0 1 || ok=0

field() { sed -n "s/.*$2=\([^ ]*\).*/\1/p" "${OUT}/$1/eval.txt" 2>/dev/null; }
A_REG=$(field refractive registered); A_RMSE=$(field refractive rmse_m)
B_RMSE=$(field pinhole_fixed rmse_m); C_RMSE=$(field opencv_selfcalib rmse_m)
echo "[demo] summary: refractive rmse=${A_RMSE} m (${A_REG} images)," \
     "pinhole-fixed rmse=${B_RMSE} m, opencv-selfcalib rmse=${C_RMSE} m"
if ! awk -v a="${A_RMSE:-nan}" -v b="${B_RMSE:-nan}" -v r="${A_REG:-0/1}" \
       -v m="${RMSE_MAX}" 'BEGIN{split(r, q, "/");
         exit !(q[1] == q[2] && a + 0 < m && a + 0 < b + 0)}'; then
  echo "[demo] check failed: need all images registered, refractive RMSE <" \
       "${RMSE_MAX} m and below the pinhole-fixed RMSE"
  ok=0
fi

if [ "${ok}" -eq 1 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
[ "${ok}" -eq 1 ]
