# JointCalib (ICRA 2023): joint camera intrinsic + LiDAR-camera extrinsic calibration.
#
# Builds the main tool (`bin/lidar2camera`, with the bundled Ceres/Eigen) and the
# LiDAR circle-centre detector (`tool/LidarCircleDetect/bin/run_lidardetection`, PCL),
# then runs a headless demo on the sample data shipped with the repository.
# CPU only; no GPU, no network access needed at run time.
#
# Build:
#   docker build --build-arg JOBS=3 -t osrr/opencalib__jointcalib:demo .
# Run the demo (prints "[demo] RESULT: PASS|FAIL"):
#   docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void --name osrr_jointcalib \
#     osrr/opencalib__jointcalib:demo
# Keep the projection images (refine*.png) and the logs on the host:
#   docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e DEMO_OUT=/out \
#     -v "$PWD/out:/out" osrr/opencalib__jointcalib:demo
# Calibrate your own data:
#   docker run --rm -v <data>:/data osrr/opencalib__jointcalib:demo \
#     /opt/jointcalib/bin/lidar2camera /data/<images_dir>/ /data/<circles.csv>
#
# The demo runs the circle detector on the bundled PCDs, the upstream calibration, an
# instrumented copy (docker/build_instrumented.sh) that prints the final extrinsic, which
# docker/evaluate.py compares with the CARLA ground truth / paper Table II, and the same
# from a perturbed initial extrinsic. Environment: see docker/run_demo.sh (DEMO_OUT, ...).

# Ubuntu 18.04: OpenCV 3.2 still exposes the C API constant CV_CALIB_FIX_PRINCIPAL_POINT
# used by the code (removed in OpenCV 4), PCL 1.8 for the circle detector.
FROM ubuntu:18.04

ARG DEBIAN_FRONTEND=noninteractive
ARG JOBS=3

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake \
        libopencv-dev libgoogle-glog-dev libgflags-dev libjsoncpp-dev \
        libpcl-dev libboost-filesystem-dev libboost-system-dev \
        python3 \
    && rm -rf /var/lib/apt/lists/*

COPY . /opt/jointcalib
WORKDIR /opt/jointcalib

# Main tool (bundled Ceres + Eigen in 3rdparty/), out-of-source build.
RUN mkdir -p build && cd build \
    && cmake .. -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF \
        -DBUILD_BENCHMARKS=OFF -DBUILD_DOCUMENTATION=OFF \
    && make -j"${JOBS}" lidar2camera \
    && test -x /opt/jointcalib/bin/lidar2camera

# LiDAR circle-centre detector (tool/LidarCircleDetect).
RUN mkdir -p tool/LidarCircleDetect/build && cd tool/LidarCircleDetect/build \
    && cmake .. && make -j"${JOBS}" \
    && test -x /opt/jointcalib/tool/LidarCircleDetect/bin/run_lidardetection

# Instrumented copy (bin/lidar2camera_instr): extra prints of the intrinsics, corner
# error and final extrinsic, optional JC_PERTURB of the initial extrinsic.
RUN bash docker/build_instrumented.sh /opt/jointcalib

RUN useradd -m -u 1000 calib && chmod +x docker/run_demo.sh
USER calib
CMD ["/opt/jointcalib/docker/run_demo.sh"]
