#include "math_utils.h"

#include <cmath>

namespace robo {

Eigen::Matrix3d EulerToRotationMatrix(double yaw, double pitch, double roll) {
  const Eigen::AngleAxisd rot_z(yaw, Eigen::Vector3d::UnitZ());
  const Eigen::AngleAxisd rot_y(pitch, Eigen::Vector3d::UnitY());
  const Eigen::AngleAxisd rot_x(roll, Eigen::Vector3d::UnitX());
  return (rot_z * rot_y * rot_x).toRotationMatrix();
}

Eigen::Matrix3d EulerToRotationMatrix(const Eigen::Vector3d& euler) {
  return EulerToRotationMatrix(euler[0], euler[1], euler[2]);
}

Eigen::Quaterniond EulerToQuaternion(double yaw, double pitch, double roll) {
  return Eigen::Quaterniond(EulerToRotationMatrix(yaw, pitch, roll));
}

Eigen::Quaterniond EulerToQuaternion(const Eigen::Vector3d& euler) {
  return Eigen::Quaterniond(EulerToRotationMatrix(euler));
}

Eigen::Matrix3d RPYToRotationMatrix(double roll, double pitch, double yaw) {
  return EulerToRotationMatrix(yaw, pitch, roll);
}

Eigen::Quaterniond RPYToQuaternion(double roll, double pitch, double yaw) {
  return Eigen::Quaterniond(RPYToRotationMatrix(roll, pitch, yaw));
}

Eigen::Quaterniond RPYToQuaternion(const Eigen::Vector3d& rpy) {
  return RPYToQuaternion(rpy[0], rpy[1], rpy[2]);
}

Eigen::Vector3d RotationMatrixToEuler(const Eigen::Matrix3d& rotation) {
  const Eigen::Vector3d ypr = rotation.eulerAngles(2, 1, 0);
  return Eigen::Vector3d(ypr[0], ypr[1], ypr[2]);
}

Eigen::Vector3d RotationMatrixToRPY(const Eigen::Matrix3d& rotation) {
  const Eigen::Vector3d ypr = rotation.eulerAngles(2, 1, 0);
  return Eigen::Vector3d(ypr[2], ypr[1], ypr[0]);
}

Eigen::Quaterniond RotationMatrixToQuaternion(
    const Eigen::Matrix3d& rotation) {
  return Eigen::Quaterniond(rotation);
}

Eigen::Vector3d QuaternionToEuler(const Eigen::Quaterniond& quaternion) {
  return RotationMatrixToEuler(quaternion.toRotationMatrix());
}

Eigen::Vector3d QuaternionToRPY(const Eigen::Quaterniond& quaternion) {
  return RotationMatrixToRPY(quaternion.toRotationMatrix());
}

Eigen::Matrix3d QuaternionToRotationMatrix(
    const Eigen::Quaterniond& quaternion) {
  return quaternion.toRotationMatrix();
}

Eigen::MatrixXd PseudoInverse(const Eigen::MatrixXd& matrix) {
  constexpr double kDamping = 0.0;
  Eigen::MatrixXd result = matrix * matrix.transpose();
  result.diagonal().array() += kDamping;
  return matrix.transpose() * result.completeOrthogonalDecomposition().pseudoInverse();
}

Eigen::MatrixXd PseudoInverseOptimized(const Eigen::MatrixXd& matrix,
                                       double epsilon) {
  Eigen::JacobiSVD<Eigen::MatrixXd> svd(matrix.rows(), matrix.cols());
  svd.compute(matrix, Eigen::ComputeThinU | Eigen::ComputeThinV);

  const auto& u = svd.matrixU();
  const auto& v = svd.matrixV();
  const auto& singular_values = svd.singularValues();

  Eigen::Index rank = singular_values.size();
  Eigen::MatrixXd singular_values_inverse(singular_values.size(),
                                          singular_values.size());
  singular_values_inverse.setZero();
  for (Eigen::Index i = 0; i < singular_values.size(); ++i) {
    if (singular_values(i) > epsilon) {
      singular_values_inverse(i, i) = 1.0 / singular_values(i);
      rank = i + 1;
    }
  }

  return v.leftCols(rank) *
         singular_values_inverse.topLeftCorner(rank, rank) *
         u.leftCols(rank).adjoint();
}

Eigen::MatrixXd PseudoInverseDynamic(const Eigen::MatrixXd& matrix,
                                     const Eigen::MatrixXd& matrix_inverse) {
  return matrix_inverse * matrix.transpose() *
         PseudoInverseOptimized(matrix * matrix_inverse * matrix.transpose());
}

Eigen::Matrix3d SkewMatrix(Eigen::Vector3d vector) {
  Eigen::Matrix3d skew;
  skew << 0.0, -vector[2], vector[1], vector[2], 0.0, -vector[0], -vector[1],
      vector[0], 0.0;
  return skew;
}

Eigen::Matrix<double, 6, 6> AdjointRepresentationMatrix(
    const Eigen::Matrix4d& transform) {
  const Eigen::Matrix3d rotation = transform.block<3, 3>(0, 0);
  const Eigen::Vector3d position = transform.block<3, 1>(0, 3);
  Eigen::Matrix<double, 6, 6> adjoint =
      Eigen::Matrix<double, 6, 6>::Zero();
  adjoint.block<3, 3>(0, 0) = rotation;
  adjoint.block<3, 3>(0, 3) = SkewMatrix(position) * rotation;
  adjoint.block<3, 3>(3, 3) = rotation;
  return adjoint;
}

int Rank(Eigen::MatrixXd& matrix) {
  Eigen::FullPivHouseholderQR<Eigen::MatrixXd> qr(matrix);
  return qr.rank();
}

Eigen::Vector3d EulerDotToOmegaBody(const Eigen::Vector3d& rpy,
                                    const Eigen::Vector3d& euler_dot) {
  const double roll = rpy[0];
  const double pitch = rpy[1];
  Eigen::Matrix3d transform = Eigen::Matrix3d::Zero();
  transform(0, 0) = 1.0;
  transform(0, 2) = -std::sin(pitch);
  transform(1, 1) = std::cos(roll);
  transform(1, 2) = std::sin(roll) * std::cos(pitch);
  transform(2, 1) = -std::sin(roll);
  transform(2, 2) = std::cos(roll) * std::cos(pitch);
  return transform * euler_dot;
}

Eigen::Vector3d EulerDotToOmegaStationary(const Eigen::Vector3d& rpy,
                                          const Eigen::Vector3d& euler_dot) {
  const double pitch = rpy[1];
  const double yaw = rpy[2];
  Eigen::Matrix3d transform = Eigen::Matrix3d::Zero();
  transform(0, 0) = std::cos(yaw) * std::cos(pitch);
  transform(0, 1) = -std::sin(yaw);
  transform(1, 0) = std::sin(yaw) * std::cos(pitch);
  transform(1, 1) = std::cos(yaw);
  transform(2, 0) = -std::sin(pitch);
  transform(2, 2) = 1.0;
  return transform * euler_dot;
}

double CubicPolynomialInterpolation(double start_position, double end_position,
                                    double ratio) {
  const double blend = -2.0 * ratio * ratio * ratio + 3.0 * ratio * ratio;
  return start_position + (end_position - start_position) * blend;
}

double LinearInterpolation(double start_position, double end_position,
                           double ratio) {
  return start_position + (end_position - start_position) * ratio;
}

}  // namespace robo
