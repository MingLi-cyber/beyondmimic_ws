#ifndef GENERAL_COMPENSATION_CONTROLLER_H
#define GENERAL_COMPENSATION_CONTROLLER_H
#include <algorithm>
#include <vector>
#include <iostream>

class GeneralCompensationController
{
public:
  GeneralCompensationController(double kp, double kd, double ts);
  ~GeneralCompensationController() = default;

  double Update();
  void set_x_desired(double x_desired) { x_desired_ = x_desired; }
  void set_x_dot_desired(double x_dot_desired)
  {
    x_dot_desired_ = x_dot_desired;
  }
  void set_x(double x) { x_ = x; }
  void set_x_dot(double x_dot) { x_dot_ = x_dot; }
  void set_u(double u) { u_ = u; }

private:
  int Sigma();
  int Sigma2();
  void Publish();

  double x_desired_;
  double x_dot_desired_;
  double x_;
  double x_pre_;
  double x_dot_;
  double x_dot_pre_;
  double x_dot_now_;
  double u_;

  double alpha_;

  double kc_;
  double kc_dot_;
  double kc_pre_;
  double kc_dot_pre_;
  double ts_;

  double kp_;
  double kd_;
};

#endif