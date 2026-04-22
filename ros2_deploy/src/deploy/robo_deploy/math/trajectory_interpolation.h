#ifndef TRAJECTORY_INTERPOLATION_H
#define TRAJECTORY_INTERPOLATION_H

#include <Eigen/Dense>

namespace robo {
double CubicPolynomial(double start_pos, double end_pos, double t, double T);
Eigen::Vector3d CubicPolynomial(Eigen::Vector3d start_pos,
                                Eigen::Vector3d end_pos, double t, double T);
Eigen::Vector3d Cycloid(Eigen::Vector3d start_pos, Eigen::Vector3d end_pos,
                        double height, double phase);
Eigen::Vector<double, 6> Cycloid(Eigen::Vector3d start_pos,
                                 Eigen::Vector3d end_pos, double height,
                                 double phase, double phase_dot);
}  // namespace robo

#endif  // TRAJECTORY_INTERPOLATION_H
