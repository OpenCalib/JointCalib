"""Evaluate the JointCalib demo logs and print "[demo] RESULT: PASS|FAIL".

Usage: evaluate.py <out_dir> <rc_upstream> <rc_instr> <rc_perturbed>

Compares the final LiDAR->camera extrinsic with the CARLA ground truth and the
result reported in Table II of the paper (t in metres, roll/pitch/yaw in degrees,
intrinsic x-y-z Euler angles of the rotation part of the 3x4 extrinsic).
"""
import glob
import math
import os
import re
import sys

GT = (0.0, 0.595, 2.5, -90.0, 0.0, 90.0)
PAPER = (-0.001, 0.5912, 2.5079, -90.002, 0.011, 90.004)
NAMES = ("t_x", "t_y", "t_z", "roll", "pitch", "yaw")
NUM = r"[-+]?[0-9]*\.?[0-9]+(?:[eE][-+]?[0-9]+)?"


def read(path):
    with open(path) as f:
        return f.read()


def value(pattern, text):
    m = re.search(pattern, text)
    return float(m.group(1)) if m else float("nan")


def extrinsic(text):
    m = re.search(r"\[instr\] extrinsic_final:\n((?:.*\n){3})", text)
    if not m:
        return None
    rows = [[float(v) for v in re.findall(NUM, line)] for line in m.group(1).splitlines()]
    if len(rows) != 3 or any(len(r) != 4 for r in rows):
        return None
    return rows


def to_pose(m):
    # R = Rx(roll) * Ry(pitch) * Rz(yaw)
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, m[0][2]))))
    roll = math.degrees(math.atan2(-m[1][2], m[2][2]))
    yaw = math.degrees(math.atan2(-m[0][1], m[0][0]))
    return (m[0][3], m[1][3], m[2][3], roll, pitch, yaw)


def env(name, default):
    return float(os.environ.get(name, default))


def main():
    out = sys.argv[1]
    rcs = [int(v) for v in sys.argv[2:5]]
    up = read(os.path.join(out, "lidar2camera.log"))
    ins = read(os.path.join(out, "instr.log"))
    per = read(os.path.join(out, "perturbed.log"))

    cv_rms = value(r"reprojection is (" + NUM + ")", up)
    lidar_up = value(r"lidar reprojection error: (" + NUM + ")", up)
    lidar_ins = value(r"lidar reprojection error: (" + NUM + ")", ins)
    boards = re.findall(r"board corners: n=\d+ mean=(" + NUM + ") px rms=(" + NUM + ")", ins)
    pngs = glob.glob(os.path.join(out, "refine*.png"))

    print("[demo] ---- summary ----")
    print("[demo] OpenCV calibrateCamera RMS (init): %.4f px" % cv_rms)
    for label, (mean, rms) in zip(("after camera-only refinement", "after joint refinement"), boards):
        print("[demo] checkerboard corners %s: mean %.4f px, rms %.4f px" % (label, float(mean), float(rms)))
    print("[demo] LiDAR circle-centre reprojection error: %.4f px (upstream binary), %.4f px (instrumented)"
          % (lidar_up, lidar_ins))
    print("[demo] paper Table I (real data, one-stage): corners 0.757 px, circle centres 1.104 px")
    print("[demo] projection images written: %d" % len(pngs))

    ok = all(rc == 0 for rc in rcs) and len(pngs) > 0
    ok = ok and lidar_up <= env("DEMO_MAX_LIDAR_ERR", 5.0) and abs(lidar_up - lidar_ins) < 1e-3
    ok = ok and len(boards) == 2 and float(boards[1][0]) <= env("DEMO_MAX_BOARD_ERR", 2.0)

    final = extrinsic(ins)
    final_p = extrinsic(per)
    if final is None or final_p is None:
        print("[demo] could not parse the final extrinsic")
        ok = False
    else:
        pose, pose_p = to_pose(final), to_pose(final_p)
        print("[demo] %-6s %10s %10s %10s %10s %12s" % ("", "GT", "paper", "this run", "|err|", "perturbed"))
        for i, n in enumerate(NAMES):
            print("[demo] %-6s %10.4f %10.4f %10.4f %10.4f %12.4f"
                  % (n, GT[i], PAPER[i], pose[i], abs(pose[i] - GT[i]), pose_p[i]))
        t_err = max(abs(pose[i] - GT[i]) for i in range(3))
        r_err = max(abs(pose[i] - GT[i]) for i in range(3, 6))
        paper_t = max(abs(PAPER[i] - GT[i]) for i in range(3))
        paper_r = max(abs(PAPER[i] - GT[i]) for i in range(3, 6))
        diff = max(abs(pose[i] - pose_p[i]) for i in range(6))
        print("[demo] max translation error %.4f m (paper %.4f m), max angle error %.4f deg (paper %.4f deg)"
              % (t_err, paper_t, r_err, paper_r))
        print("[demo] perturbed start converged to the same extrinsic: max |diff| %.2e" % diff)
        ok = ok and t_err <= env("DEMO_MAX_T_ERR", 0.02) and r_err <= env("DEMO_MAX_R_ERR", 0.1)
        ok = ok and diff < 1e-3

    print("[demo] RESULT: %s" % ("PASS" if ok else "FAIL"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
