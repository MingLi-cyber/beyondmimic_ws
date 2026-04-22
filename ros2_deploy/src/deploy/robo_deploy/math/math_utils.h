#ifndef ROBO_MATH_UTILS_H
#define ROBO_MATH_UTILS_H

#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace robo {

Eigen::Matrix3d EulerToRotationMatrix(double yaw, double pitch, double roll);
Eigen::Matrix3d EulerToRotationMatrix(const Eigen::Vector3d& euler);
Eigen::Quaterniond EulerToQuaternion(double yaw, double pitch, double roll);
Eigen::Quaterniond EulerToQuaternion(const Eigen::Vector3d& euler);
Eigen::Matrix3d RPYToRotationMatrix(double roll, double pitch, double yaw);
Eigen::Quaterniond RPYToQuaternion(double roll, double pitch, double yaw);
Eigen::Quaterniond RPYToQuaternion(const Eigen::Vector3d& rpy);
Eigen::Vector3d RotationMatrixToEuler(const Eigen::Matrix3d& rotation);
Eigen::Vector3d RotationMatrixToRPY(const Eigen::Matrix3d& rotation);
Eigen::Quaterniond RotationMatrixToQuaternion(
    const Eigen::Matrix3d& rotation);
Eigen::Vector3d QuaternionToEuler(const Eigen::Quaterniond& quaternion);
Eigen::Vector3d QuaternionToRPY(const Eigen::Quaterniond& quaternion);
Eigen::Matrix3d QuaternionToRotationMatrix(
    const Eigen::Quaterniond& quaternion);
Eigen::MatrixXd PseudoInverse(const Eigen::MatrixXd& matrix);
Eigen::MatrixXd PseudoInverseOptimized(const Eigen::MatrixXd& matrix,
                                       double epsilon = 1e-9);
Eigen::MatrixXd PseudoInverseDynamic(const Eigen::MatrixXd& matrix,
                                     const Eigen::MatrixXd& matrix_inverse);
Eigen::Matrix3d SkewMatrix(Eigen::Vector3d vector);
Eigen::Matrix<double, 6, 6> AdjointRepresentationMatrix(
    const Eigen::Matrix4d& transform);
Eigen::Vector3d EulerDotToOmegaBody(const Eigen::Vector3d& rpy,
                                    const Eigen::Vector3d& euler_dot);
Eigen::Vector3d EulerDotToOmegaStationary(const Eigen::Vector3d& rpy,
                                          const Eigen::Vector3d& euler_dot);
double CubicPolynomialInterpolation(double start_position, double end_position,
                                    double ratio);
double LinearInterpolation(double start_position, double end_position,
                           double ratio);
int Rank(Eigen::MatrixXd& matrix);

namespace MathUtils {

inline Eigen::Matrix3d EulerToRotationMatrix(double yaw, double pitch,
                                             double roll) {
  return robo::EulerToRotationMatrix(yaw, pitch, roll);
}

inline Eigen::Matrix3d EulerToRotationMatrix(const Eigen::Vector3d& euler) {
  return robo::EulerToRotationMatrix(euler);
}

inline Eigen::Quaterniond EulerToQuaternion(const Eigen::Vector3d& euler) {
  return robo::EulerToQuaternion(euler);
}

inline Eigen::Quaterniond RotationMatrixToQuaternion(
    const Eigen::Matrix3d& rotation) {
  return robo::RotationMatrixToQuaternion(rotation);
}

inline Eigen::Vector3d QuaternionToEuler(
    const Eigen::Quaterniond& quaternion) {
  return robo::QuaternionToEuler(quaternion);
}

inline Eigen::Vector3d QuaternionToRPY(const Eigen::Quaterniond& quaternion) {
  return robo::QuaternionToRPY(quaternion);
}

}  // namespace MathUtils

}  // namespace robo

#endif
