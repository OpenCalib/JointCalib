#!/usr/bin/env bash
# Builds bin/lidar2camera_instr: the same program as bin/lidar2camera, compiled from a
# copy of src/camera_calibrator.cpp with the snippets in docker/instr/ inserted:
#  - prints (marked "[instr]") of the intrinsics/distortion after the OpenCV
#    initialisation, after the camera-only refinement and after the joint refinement,
#    and of the final LiDAR->camera extrinsic (upstream keeps these in local variables);
#  - an optional perturbation of the hard-coded initial extrinsic via JC_PERTURB
#    (unset = identical behaviour to bin/lidar2camera).
# The upstream source files are not modified. Must run after the main CMake build.
# Usage: build_instrumented.sh [repo root, default /opt/jointcalib]
set -euo pipefail

ROOT="${1:-/opt/jointcalib}"
SNIP="${ROOT}/docker/instr"
WORK="$(mktemp -d)"
SRC="${WORK}/camera_calibrator.cpp"
cp "${ROOT}/src/camera_calibrator.cpp" "${SRC}"

insert_after() {  # <exact anchor line text> <snippet file>
    local n
    n="$(grep -cF "$1" "${SRC}")"
    [ "${n}" = 1 ] || { echo "anchor not unique (${n}): $1" >&2; exit 1; }
    local line
    line="$(grep -nF "$1" "${SRC}" | cut -d: -f1)"
    sed -i "${line}r $2" "${SRC}"
}
# Insert from the bottom up so that earlier line numbers stay valid.
insert_after 'initial_extrinsic, lidar_point_pairs);' "${SNIP}/after_joint.inc"
insert_after 'std::cout << initial_extrinsic << std::endl;' "${SNIP}/after_initial.inc"
insert_after 'this->refine_all(camera_intrinsic, distort, vec_extrinsics);' "${SNIP}/after_stage1.inc"
insert_after 'std::cout << "reprojection is " << re_error << std::endl;' "${SNIP}/after_opencv.inc"

read -r -a OPENCV_LIBS <<< "$(pkg-config --libs opencv)"
c++ -std=c++11 -O3 -DNDEBUG -include cstdio -include cstdlib \
    -I"${ROOT}/3rdparty/eigen3" -I"${ROOT}/3rdparty/ceres/include" \
    -I"${ROOT}/3rdparty/ceres/internal/ceres/miniglog" \
    -I"${ROOT}/build/3rdparty/ceres/config" -I"${ROOT}/include" -I"${ROOT}/src" \
    -isystem /usr/include/opencv \
    -o "${ROOT}/bin/lidar2camera_instr" \
    "${ROOT}/src/lidar2camera.cpp" "${SRC}" "${ROOT}/src/nonlinear_optimizer.cpp" \
    "${ROOT}/build/3rdparty/ceres/lib/libceres.a" -lpthread -llapack -lblas \
    "${OPENCV_LIBS[@]}"
rm -rf "${WORK}"
echo "built ${ROOT}/bin/lidar2camera_instr"
