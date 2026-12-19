  std::cout << "[instr] K_final:\n" << camera_intrinsic << "\n[instr] dist_final: " << distort.transpose()
            << "\n[instr] extrinsic_final:\n" << std::setprecision(10) << initial_extrinsic
            << std::setprecision(6) << std::endl;
  {  // [instr] checkerboard-corner reprojection error with the current parameters
     // (same board model as the upstream ReprojectionError: point (x, y, 1), radial k1, k2)
    double jc_se = 0, jc_sa = 0;
    int jc_n = 0;
    for (size_t b = 0; b < vec_extrinsics.size(); ++b) {
      for (size_t j = 0; j < _imgs_pts[b].size(); ++j) {
        Eigen::Vector3d p = vec_extrinsics[b].block<3, 3>(0, 0) *
                                Eigen::Vector3d(_boards_pts[b][j].x, _boards_pts[b][j].y, 1.0) +
                            vec_extrinsics[b].block<3, 1>(0, 3);
        double x = p(0) / p(2), y = p(1) / p(2), r2 = x * x + y * y;
        double c = 1.0 + distort(0) * r2 + distort(1) * r2 * r2;
        double du = camera_intrinsic(0, 0) * x * c + camera_intrinsic(0, 1) * y * c +
                    camera_intrinsic(0, 2) - _imgs_pts[b][j].x;
        double dv = camera_intrinsic(1, 1) * y * c + camera_intrinsic(1, 2) - _imgs_pts[b][j].y;
        jc_se += du * du + dv * dv;
        jc_sa += std::sqrt(du * du + dv * dv);
        ++jc_n;
      }
    }
    std::cout << "[instr] board corners: n=" << jc_n << " mean=" << jc_sa / jc_n
              << " px rms=" << std::sqrt(jc_se / jc_n) << " px" << std::endl;
  }
