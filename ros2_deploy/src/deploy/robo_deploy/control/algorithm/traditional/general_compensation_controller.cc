#include "general_compensation_controller.h"

GeneralCompensationController::GeneralCompensationController(double kp,
                                                             double kd,
                                                             double ts)
{
  x_ = 0;
  x_pre_ = 0;
  x_desired_ = 0;
  x_dot_ = 0;
  x_dot_pre_ = 0;
  x_dot_now_ = 0;
  x_dot_desired_ = 0;
  u_ = 0;

  kc_ = 0;
  kc_dot_ = 0;
  kc_pre_ = 0;
  kc_dot_pre_ = 0;
  alpha_ = 0.99;

  kp_ = kp;
  kd_ = kd;
  ts_ = ts;
}

int GeneralCompensationController::Sigma()
{
  if (x_ > 0 || (x_ == 0 && u_ > 0))
  {
    return 1;
  }
  else if (x_ < 0 || (x_ == 0 && u_ < 0))
  {
    return -1;
  }
  else if (x_ == 0 && u_ == 0)
  {
    return 0;
  }
  spdlog::error("Sigma calculate error!");
  return -2;
}

int GeneralCompensationController::Sigma2()
{
  if (x_ >= 0 || (x_ == 0 && u_ > 0))
  {
    return 1;
  }
  else if (x_ < 0 || (x_ == 0 && u_ < 0))
  {
    return 1;
  }
  else if (x_ == 0 && u_ == 0)
  {
    return 0;
  }
  spdlog::error("Sigma calculate error!");
  return -2;
}

double GeneralCompensationController::Update()
{
  x_dot_ = (x_ - x_pre_) / ts_;
  x_dot_now_ = alpha_ * x_dot_pre_ + (1 - alpha_) * x_dot_;

  double error_x = x_desired_ - x_;
  double error_x_dot = x_dot_desired_ - x_dot_now_;
  if (std::abs(x_dot_now_) < 1e-3 && std::abs(error_x) < 1e-3)
  {
    kc_dot_ = 0;
  }
  else
  {
    kc_dot_ = Sigma2() * (kp_ * error_x + kd_ * error_x_dot);
  }
  kc_ = kc_pre_ + (kc_dot_pre_ + kc_dot_) * ts_ / 2;

  kc_pre_ = kc_;
  kc_dot_pre_ = kc_dot_;
  kc_ = Sigma2() * kc_;
  x_pre_ = x_;
  x_dot_pre_ = x_dot_now_;

  Publish();

  return kc_;
}

void GeneralCompensationController::Publish()
{
  // double sigma = Sigma();
  // ros_publisher_->Publish("L2C/WBC/GeneralCompensationController/x", x_);
  // ros_publisher_->Publish("L2C/WBC/GeneralCompensationController/x_desired",
  //                         x_desired_);
  // ros_publisher_->Publish("L2C/WBC/GeneralCompensationController/sigma", sigma);
  // ros_publisher_->Publish("L2C/WBC/GeneralCompensationController/x_dot",
  //                         x_dot_);
  // ros_publisher_->Publish("L2C/WBC/GeneralCompensationController/x_dot_now",
  //                         x_dot_now_);
  // ros_publisher_->Publish("L2C/WBC/GeneralCompensationController/kc_dot",
  //                         kc_dot_);
  // ros_publisher_->Publish("L2C/WBC/GeneralCompensationController/kc", kc_);
}
