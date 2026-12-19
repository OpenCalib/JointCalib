  // [instr] optional perturbation of the initial extrinsic:
  // JC_PERTURB="droll,dpitch,dyaw,dtx,dty,dtz" (degrees about the camera x,y,z axes; metres)
  if (const char *jc_p = std::getenv("JC_PERTURB")) {
    double v[6] = {0, 0, 0, 0, 0, 0};
    std::sscanf(jc_p, "%lf,%lf,%lf,%lf,%lf,%lf", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]);
    const double d2r = M_PI / 180.0;
    Eigen::Matrix3d dR = (Eigen::AngleAxisd(v[2] * d2r, Eigen::Vector3d::UnitZ()) *
                          Eigen::AngleAxisd(v[1] * d2r, Eigen::Vector3d::UnitY()) *
                          Eigen::AngleAxisd(v[0] * d2r, Eigen::Vector3d::UnitX())).toRotationMatrix();
    initial_extrinsic.block<3, 3>(0, 0) = dR * initial_extrinsic.block<3, 3>(0, 0);
    initial_extrinsic.col(3) += Eigen::Vector3d(v[3], v[4], v[5]);
    std::cout << "[instr] extrinsic_initial_perturbed:\n" << std::setprecision(10)
              << initial_extrinsic << std::setprecision(6) << std::endl;
  }
