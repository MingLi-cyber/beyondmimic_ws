#ifndef WBC_WEIGHT_H
#define WBC_WEIGHT_H

#include <algorithm>
#include <array>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Dense>
#include <qpOASES.hpp>
#include <yaml-cpp/yaml.h>

#include "pd_controller.h"
#include "../../robot_model.h"

namespace robo
{

  enum class Task
  {
    DoubleSupportContact = 0,
    CoM,
    BaseRotation,
    JointPosture,
  };

  const std::unordered_map<Task, std::string> kTaskToString = {
      {Task::DoubleSupportContact, "DoubleSupportContact"},
      {Task::CoM, "CoM"},
      {Task::BaseRotation, "BaseRotation"},
      {Task::JointPosture, "JointPosture"},
  };

  const std::unordered_map<Task, int> kTaskToTaskNum = {
      {Task::DoubleSupportContact, 12},   // 每脚 6D wrench（force + moment），共两脚
      {Task::CoM, 3},
      {Task::BaseRotation, 3},
      {Task::JointPosture, kNumJoints},
  };

  struct TaskData
  {
    Task task = Task::CoM;
    int task_num = 0;
    std::string task_name;
    double weight = 1.0;
    Eigen::VectorXd kp;
    Eigen::VectorXd kd;
    Eigen::VectorXd x_desired;
    Eigen::VectorXd x_actual;
    Eigen::VectorXd xdot_desired;
    Eigen::VectorXd xdot_actual;
    Eigen::VectorXd xddot_desired;
    PdController<Eigen::VectorXd> pd_controller;
    Eigen::MatrixXd J_task;
    Eigen::VectorXd Jdot_task_times_qdot;
    Eigen::VectorXd b_task;

    TaskData() = default;
    explicit TaskData(Task task_in);

    void Update();
  };

  class WbcWeight
  {
  public:
    WbcWeight();

    void Run(RobotModel &robot_model);

    void set_weight() {}
    void set_hierarchical() {}
    void set_mu(double mu_x, double mu_y)
    {
      mu_x_ = mu_x;
      mu_y_ = mu_y;
    }

    TaskData &task(Task task) { return tasks_data_.at(task); }
    const TaskData &task(Task task) const { return tasks_data_.at(task); }

    Eigen::VectorXd tau() const { return tau_; }
    Eigen::VectorXd f_contact() const { return f_contact_; }

    std::vector<Task> active_tasks_;

  private:
    void LoadParameters();
    void CalculateTaskJacobian(RobotModel &robot_model);
    void DoubleSupportContactTask(RobotModel &robot_model);
    void CoMTask(RobotModel &robot_model);
    void BaseRotationTask(RobotModel &robot_model);
    void JointPostureTask(RobotModel &robot_model);
    void BuildQpConstraints(const RobotModel &robot_model);
    void QpSolver(const RobotModel &robot_model);

    std::array<std::string, 2> support_frame_names_ = {"foot_l_link", "foot_r_link"};
    std::vector<Task> all_tasks_;
    std::unordered_map<Task, TaskData> tasks_data_;

    int num_all_tasks_ = 0;
    int num_contact_tasks_ = 0;

    double mu_x_ = 0.5;
    double mu_y_ = 0.5;
    double fz_max_ = 1000.0;
    double foot_half_length_x_ = 0.12;   // lx：my/CoP_x 约束
    double foot_half_width_y_ = 0.05;    // ly：mx/CoP_y 约束
    double mu_yaw_ = 0.05;               // mz 偏航摩擦
    double dynamics_weight_ = 100.0;
    double qddot_regularization_ = 1e-4;
    double tau_regularization_ = 1e-5;
    double contact_regularization_ = 1e-6;

    Eigen::MatrixXd J_contact_;
    Eigen::MatrixXd Jdot_contact_;
    Eigen::MatrixXd J_task_all_;
    Eigen::VectorXd b_task_all_;

    Eigen::VectorXd tau_;
    Eigen::VectorXd f_contact_;
    Eigen::VectorXd solve_;

    Eigen::VectorXd lb_;
    Eigen::VectorXd ub_;
    Eigen::VectorXd lbA_;
    Eigen::VectorXd ubA_;
    Eigen::MatrixXd Ac_;

    YAML::Node config_;
  };

} // namespace robo

#endif
