#!/usr/bin/env bash
# Headless demo of JointCalib on the sample data bundled with the repository
# (33 simulated 1920x1200 board images + data/circle.csv with the LiDAR circle centres).
#  1. LiDAR circle-centre detection on the 10 bundled PCD scans (tool/LidarCircleDetect).
#  2. Upstream joint calibration: bin/lidar2camera data/intrinsic/ data/circle.csv
#     (OpenCV initialisation, Ceres refinement of intrinsics + board poses, then joint
#     refinement with the LiDAR circle centres); writes refine*.png projection images.
#  3. Same program with extra prints (bin/lidar2camera_instr, see build_instrumented.sh):
#     intrinsics, checkerboard-corner error, and the final LiDAR->camera extrinsic, which
#     is compared with the ground truth and the result of the paper's Table II (CARLA).
#  4. The instrumented run again from a perturbed initial extrinsic (JC_PERTURB).
# Prints "[demo] RESULT: PASS|FAIL" (exit code 0|1).
# Environment: DEMO_OUT (output directory; default: new temporary directory),
#   DEMO_PERTURB ["5,-5,5,0.3,-0.2,0.3"] (deg, deg, deg, m, m, m),
#   DEMO_MAX_LIDAR_ERR [5.0] px, DEMO_MAX_BOARD_ERR [2.0] px (mean corner error),
#   DEMO_MAX_T_ERR [0.02] m, DEMO_MAX_R_ERR [0.1] deg (vs Table II ground truth).
set -u

ROOT=/opt/jointcalib
OUT="${DEMO_OUT:-$(mktemp -d)}"
PERTURB="${DEMO_PERTURB:-5,-5,5,0.3,-0.2,0.3}"
mkdir -p "${OUT}"
echo "[demo] output directory: ${OUT}"

echo "[demo] step 1: LiDAR circle-centre detection on ${ROOT}/tool/LidarCircleDetect/data/"
(cd "${OUT}" && "${ROOT}/tool/LidarCircleDetect/bin/run_lidardetection" \
    "${ROOT}/tool/LidarCircleDetect/data/") > "${OUT}/lidar_detection.log" 2>&1
DET_RC=$?
echo "[demo] circle detection exit code ${DET_RC}; detected circle centres (x y z, LiDAR frame):"
grep -E '^-?[0-9.e+-]+ {4}-?[0-9.e+-]+ {4}-?[0-9.e+-]+$' "${OUT}/lidar_detection.log"

run_calib() {  # <binary> <log name>
    (cd "${OUT}" && "$1" "${ROOT}/data/intrinsic/" "${ROOT}/data/circle.csv") \
        > "${OUT}/$2" 2>&1
}

echo "[demo] step 2: upstream joint calibration (bin/lidar2camera)"
run_calib "${ROOT}/bin/lidar2camera" lidar2camera.log
CAL_RC=$?
grep -E 'reprojection' "${OUT}/lidar2camera.log"
echo "[demo] exit code ${CAL_RC}"

echo "[demo] step 3: instrumented run (bin/lidar2camera_instr), hard-coded initial extrinsic"
mkdir -p "${OUT}/instr"
(cd "${OUT}/instr" && "${ROOT}/bin/lidar2camera_instr" "${ROOT}/data/intrinsic/" \
    "${ROOT}/data/circle.csv") > "${OUT}/instr.log" 2>&1
INS_RC=$?
grep -A3 -E '^\[instr\]|lidar reprojection' "${OUT}/instr.log" | grep -v -E '^(--|block_|detect_|callbacks|trust_|  *[0-9]+  )'

echo "[demo] step 4: instrumented run from a perturbed initial extrinsic (JC_PERTURB=${PERTURB})"
mkdir -p "${OUT}/perturbed"
(cd "${OUT}/perturbed" && JC_PERTURB="${PERTURB}" "${ROOT}/bin/lidar2camera_instr" \
    "${ROOT}/data/intrinsic/" "${ROOT}/data/circle.csv") > "${OUT}/perturbed.log" 2>&1
PER_RC=$?
grep -A3 -E 'extrinsic_|lidar reprojection' "${OUT}/perturbed.log" | grep -v -E '^(--|block_|detect_|callbacks|trust_)'

python3 -I "${ROOT}/docker/evaluate.py" "${OUT}" "${CAL_RC}" "${INS_RC}" "${PER_RC}"
