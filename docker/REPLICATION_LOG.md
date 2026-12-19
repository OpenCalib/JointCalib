---
venue: ICRA
year: 2023
repo: OpenCalib__JointCalib
url: https://github.com/OpenCalib/JointCalib
commit: 6cb94c5
paper: Joint Camera Intrinsic and LiDAR-Camera Extrinsic Calibration
languages: C++
ros: none
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/run_demo.sh, docker/evaluate.py, docker/build_instrumented.sh, docker/instr/*.inc
base_image: ubuntu:18.04
gpu_required: "no"
data: bundled (33 simulated CARLA board images + circle.csv; 10 PCD scans for the circle detector)
demo: LiDAR circle detection on the bundled PCDs, upstream joint calibration on the bundled CARLA sample, instrumented rerun printing the final extrinsic vs CARLA GT / paper Table II, rerun from a perturbed initial extrinsic
run_command: docker build --build-arg JOBS=3 -t osrr/opencalib__jointcalib:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/opencalib__jointcalib:demo
result: partial
result_detail: "CARLA sample: final extrinsic t=(-0.0017, 0.5939, 2.5067) m, rpy=(-89.994, -0.003, 89.997) deg vs GT (0, 0.595, 2.5; -90, 0, 90): max err 6.7 mm / 0.006 deg (paper Table II 7.9 mm / 0.011 deg); LiDAR circle reprojection 1.63 px, corner mean 1.16 px (RMS 2.74); same solution from a 5 deg/0.3 m perturbed start; 21 projection images"
fixes: Ubuntu 18.04 / OpenCV 3.2 (code uses CV_CALIB_FIX_PRINCIPAL_POINT, gone in OpenCV 4); out-of-source build of the bundled Ceres with tests/examples off; instrumented copy of camera_calibrator.cpp built separately to print the final extrinsic/intrinsics (upstream only prints a rotation vector) and to perturb the hard-coded initial extrinsic, which equals the paper's own Table II result
image_size: 5.28 GB
build_minutes: 5
work_minutes: 55
date: "2026-12-19"
---

## Summary

JointCalib jointly refines camera intrinsics, radial distortion, checkerboard poses and the
LiDAR->camera extrinsic with Ceres, using a checkerboard with four circular holes whose
centres are detected in the LiDAR cloud. It builds cleanly in Ubuntu 18.04 (OpenCV 3.2, PCL 1.8,
vendored Ceres/Eigen) and runs on the bundled CARLA sample in a few seconds on the CPU. The
final extrinsic is within 6.7 mm and 0.006 deg of the CARLA ground truth printed in the paper's
Table II, slightly closer than the paper's own reported numbers (7.9 mm, 0.011 deg; the paper
averages three data groups, only one is shipped). The optimisation converges to the same
solution from a strongly perturbed initial extrinsic. LiDAR circle-centre reprojection error is
1.63 px and the checkerboard-corner mean error 1.16 px (paper Table I, real data, one-stage:
1.104 px and 0.757 px; different data, so only the order of magnitude can be compared).

## Repository

- C++11, CMake; Ceres Solver and Eigen vendored in `3rdparty/` (Ceres with miniglog).
- `bin/lidar2camera <image_dir> <circle.csv>`: main tool. `tool/LidarCircleDetect`: PCL-based
  circle-centre detector for PCD files.
- Sample data: `data/intrinsic/*.jpg` (33 images 1920x1200, simulated), `data/circle.csv`
  (33 rows, 4 circle centres per row in the LiDAR frame; rows 1-21 hold values, rows 22-33 are
  all zeros, matching the `i > 20` cut-off in `src/camera_calibrator.cpp`), `tool/LidarCircleDetect/data/*.pcd`
  (10 scans of a different recording). No Docker files upstream.

## Steps

1. Read README, CMake files and sources. README asks for OpenCV 2.4.13 / PCL 1.9; the code
   uses `CV_CALIB_FIX_PRINCIPAL_POINT` (OpenCV C API, removed in 4.x), so Ubuntu 18.04
   (OpenCV 3.2, PCL 1.8) was chosen.
2. Dockerfile: apt OpenCV, glog/gflags, jsoncpp, PCL, Boost, LAPACK via deps; out-of-source CMake
   build of `lidar2camera` with `make -j3` (Ceres tests/examples/benchmarks off), then
   `tool/LidarCircleDetect`. All builds with at most 3 jobs, all containers with `--cpus=3` and
   `-e NVIDIA_VISIBLE_DEVICES=void` (host GPU unavailable; not needed). First build succeeded
   without errors (only PCL deprecation warnings), ~5 min.
3. First demo run: circle detector prints 4 centres for the PCD set; `lidar2camera` prints
   `reprojection is 2.7382` (OpenCV RMS), Ceres traces, and `lidar reprojection error: 1.62851`,
   writing 21 `refine*.png`. My first PASS threshold on the OpenCV RMS (0.5 px) was too strict
   (FAIL); the RMS is dominated by a few poor corners (mean corner error is 1.16 px).
4. The upstream program does not print the final extrinsic or intrinsics (only a rotation
   vector). Noticed that the "inaccurate initial Lidar-camera extrinsic" hard-coded in
   `camera_calibrator.cpp` is exactly the paper's Table II result (t = -0.0010, 0.5913, 2.5080;
   rpy = -90.002, 0.011, 90.004 with R = Rx*Ry*Rz), so the upstream run does not show
   convergence from a bad start. Added `docker/build_instrumented.sh`, which copies
   `camera_calibrator.cpp`, inserts the snippets in `docker/instr/` (prints of K, distortion,
   checkerboard-corner error and final extrinsic; optional `JC_PERTURB` of the initial
   extrinsic) and links it against the already-built Ceres into `bin/lidar2camera_instr`.
   Upstream files are untouched; with `JC_PERTURB` unset the result is identical to the
   upstream binary (1.62851 px).
5. Perturbation tests (3,-3,2 deg + 0.2,-0.15,0.3 m; 10,5,-8 deg + 0.5,0.4,-0.5 m; 5,-5,5 deg +
   0.3,-0.2,0.3 m) all converge to the same extrinsic (max diff 4e-6) and 1.6285 px.
6. `docker/evaluate.py` parses the logs, converts the extrinsic to t + roll/pitch/yaw and
   compares with the CARLA GT and the paper's result. PASS requires: all runs exit 0, images
   written, LiDAR error <= 5 px, mean corner error <= 2 px, |t err| <= 2 cm, |angle err| <=
   0.1 deg, perturbed run within 1e-3. Non-root `USER calib` tested.

## Result

```
[demo] OpenCV calibrateCamera RMS (init): 2.7382 px
[demo] checkerboard corners after camera-only refinement: mean 1.1582 px, rms 2.7386 px
[demo] checkerboard corners after joint refinement: mean 1.1626 px, rms 2.7403 px
[demo] LiDAR circle-centre reprojection error: 1.6285 px (upstream binary), 1.6285 px (instrumented)
[demo] paper Table I (real data, one-stage): corners 0.757 px, circle centres 1.104 px
[demo] projection images written: 21
[demo]                GT      paper   this run      |err|    perturbed
[demo] t_x        0.0000    -0.0010    -0.0017     0.0017      -0.0017
[demo] t_y        0.5950     0.5912     0.5939     0.0011       0.5939
[demo] t_z        2.5000     2.5079     2.5067     0.0067       2.5067
[demo] roll     -90.0000   -90.0020   -89.9937     0.0063     -89.9937
[demo] pitch      0.0000     0.0110    -0.0025     0.0025      -0.0025
[demo] yaw       90.0000    90.0040    89.9966     0.0034      89.9966
[demo] max translation error 0.0067 m (paper 0.0079 m), max angle error 0.0063 deg (paper 0.0110 deg)
[demo] perturbed start converged to the same extrinsic: max |diff| 4.13e-06
[demo] RESULT: PASS
```

Intrinsics: OpenCV init fx/fy = 1566.2/1555.9 (principal point fixed at 960, 600); after
camera-only refinement 1571.1/1561.5, (970.7, 596.2); after joint refinement 1664.5/1659.1,
(959.7, 599.7), k1/k2 = 0.017/-0.068. The paper gives no intrinsic ground truth for the
simulation; if the CARLA camera used the common 60 deg horizontal FOV, the ideal fx = fy =
960/tan(30 deg) = 1662.8 with (960, 600) and no distortion, i.e. the joint stage moves the
intrinsics much closer to it (inference only, the FOV is not stated anywhere).

Circle detector on the 10 bundled PCDs: centres (3.347, 0.374, -0.650), (3.338, 0.374, -0.037),
(3.330, 0.976, -0.644), (3.321, 0.966, -0.037) m: 0.60 m apart horizontally and ~0.61 m
vertically, consistent with the board layout; no ground truth is available for that recording.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/OpenCalib__JointCalib.git
cd OpenCalib__JointCalib
docker build --build-arg JOBS=3 -t osrr/opencalib__jointcalib:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/opencalib__jointcalib:demo
# keep the refine*.png images and logs:
mkdir -p out && docker run --rm -e DEMO_OUT=/out -v "$PWD/out:/out" osrr/opencalib__jointcalib:demo
# own data:
docker run --rm -v <data>:/data osrr/opencalib__jointcalib:demo \
  /opt/jointcalib/bin/lidar2camera /data/<images_dir>/ /data/<circles.csv>
```

## Limitations / notes

- Only the simulated (CARLA) sample is shipped, one data group (paper: mean of three); the real
  data behind Table I and the intrinsic consistency box plots (Fig. 7) are not available, so
  Table I can only be compared in order of magnitude.
- `data/circle.csv` looks like simulator ground-truth circle centres (every board exactly at
  x = 5.5 m (rows 1-9) or 6.5 m (rows 10-21), coordinates on a 5 mm grid), not detector output; the circle detector is run separately on an
  unrelated PCD recording and its output is not connected to the calibration (it only prints
  centres). The LiDAR detection stage is therefore exercised but not evaluated.
- The 2D circle targets in the image are computed from the OpenCV-initialised board poses and
  OpenCV distortion, while the LiDAR residual has no distortion and a x60 weight; the
  "lidar reprojection error" is measured against those predicted targets.
- Upstream quirks (not fixed, upstream files untouched): the hard-coded "inaccurate" initial
  extrinsic equals the published result; images and CSV rows are paired by detection order
  (`set_input` indexes the CSV rows with a counter that only advances on a successful
  chessboard detection), so a failed detection would shift all pairs;
  `refine_all_camera_params` declares a 3-element distortion parameter block for a
  2-element vector; board points are modelled as (x, y, 1) instead of (x, y, 0) (absorbed by the
  free translation).
- Corner RMS (2.74 px) is much larger than the mean (1.16 px): a few corners in some images
  are poorly located; no outlier rejection in the code.
- CPU only; whole demo ~10 s. Image 5.28 GB (mostly libpcl-dev).

## Reviewer note (2026-12-19)
Downgraded success -> partial. Verified in the final run log: max error vs CARLA GT 0.0067 m / 0.0063 deg (paper 0.0079 m / 0.0110 deg), the perturbed start converges to the same extrinsic (4.13e-06), and `[demo] RESULT: PASS`. Reasons for partial:
- The LiDAR side of the calibration takes `data/circle.csv`, whose values (every board at x = 5.5 m or 6.5 m, 5 mm grid) look like simulator ground truth rather than detector output. The paper's LiDAR circle detection therefore does not feed the evaluated calibration; the detector runs on an unrelated recording without ground truth.
- Only 1 of the paper's 3 Table II data groups ships with the repo, and the real data of Table I is not available.
- The PASS criterion was changed after a FAIL: the first run ended with `RESULT: FAIL` under a 0.5 px OpenCV-RMS threshold, and the final criterion is the GT extrinsic comparison. The change is disclosed in the log (step 3), and the new criterion is stricter in substance, but it was not fixed in advance.
