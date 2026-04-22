#include "wbc_weight.h"

#include <cstdlib>
#include <stdexcept>

#include <spdlog/spdlog.h>

#include "../../../math/math_utils.h"

namespace robo
{

  namespace
  {

    Eigen::VectorXd MapVector(const YAML::Node &node)
    {
      return Eigen::VectorXd::Map(node.as<std::vector<double>>().data(),
                                  node.as<std::vector<double>>().size());
    }

  } // namespace

  TaskData::TaskData(Task task_in) : task(task_in)
  {
    task_num = kTaskToTaskNum.at(task);
    task_name = kTaskToString.at(task);
    kp = Eigen::VectorXd::Zero(task_num);
    kd = Eigen::VectorXd::Zero(task_num);
    x_desired = Eigen::VectorXd::Zero(task_num);
    x_actual = Eigen::VectorXd::Zero(task_num);
    xdot_desired = Eigen::VectorXd::Zero(task_num);
    xdot_actual = Eigen::VectorXd::Zero(task_num);
    xddot_desired = Eigen::VectorXd::Zero(task_num);
    pd_controller =
        PdController<Eigen::VectorXd>(kp, kd, x_desired, xdot_desired);
    J_task = Eigen::MatrixXd::Zero(task_num, kNumJoints + 6);
    Jdot_task_times_qdot = Eigen::VectorXd::Zero(task_num);
    b_task = Eigen::VectorXd::Zero(task_num);
  }

  void TaskData::Update()
  {
    pd_controller.set_kp(kp);
    pd_controller.set_kd(kd);
    pd_controller.set_x_desired(x_desired);
    pd_controller.set_x_actual(x_actual);
    pd_controller.set_xdot_desired(xdot_desired);
    pd_controller.set_xdot_actual(xdot_actual);
    xddot_desired = pd_controller.Update();
    for (int i = 0; i < xddot_desired.size(); ++i)
    {
      xddot_desired[i] = std::clamp(xddot_desired[i], -500.0, 500.0);
    }
    b_task = xddot_desired - Jdot_task_times_qdot;
  }

  WbcWeight::WbcWeight()
  {
    all_tasks_ = {
        Task::DoubleSupportContact,
        Task::CoM,
        Task::BaseRotation,
        Task::JointPosture,
    };
    for (Task task : all_tasks_)
    {
      tasks_data_.emplace(task, TaskData(task));
    }

    LoadParameters();

    num_contact_tasks_ = kTaskToTaskNum.at(Task::DoubleSupportContact);
    J_contact_ = Eigen::MatrixXd::Zero(num_contact_tasks_, kNumJoints + 6);
    Jdot_contact_ = Eigen::MatrixXd::Zero(num_contact_tasks_, kNumJoints + 6);
    tau_ = Eigen::VectorXd::Zero(kNumJoints);
    f_contact_ = Eigen::VectorXd::Zero(num_contact_tasks_);
    solve_ = Eigen::VectorXd::Zero(2 * kNumJoints + 6 + num_contact_tasks_);
  }

  void WbcWeight::Run(RobotModel &robot_model)
  {
    CalculateTaskJacobian(robot_model);
    QpSolver(robot_model);
  }

  void WbcWeight::LoadParameters()
  {
    const std::string workspace_path = std::getenv("PROJECT_ROOT_DIR");
    const bool sim_enabled = std::string(std::getenv("SIM_ENABLE")) == "true";

    const std::string config_path =
        workspace_path +
        (sim_enabled
             ? "/src/deploy/robo_deploy/control/algorithm/traditional/wbc_parameters_sim.yaml"
             : "/src/deploy/robo_deploy/control/algorithm/traditional/wbc_parameters_physics.yaml");

    config_ = YAML::LoadFile(config_path);

    mu_x_ = config_["double_support_contact"]["mu_x"].as<double>();
    mu_y_ = config_["double_support_contact"]["mu_y"].as<double>();
    fz_max_ = config_["double_support_contact"]["fz_max"].as<double>();
    foot_half_length_x_ = config_["double_support_contact"]["foot_half_length_x"].as<double>();
    foot_half_width_y_  = config_["double_support_contact"]["foot_half_width_y"].as<double>();
    mu_yaw_             = config_["double_support_contact"]["mu_yaw"].as<double>();

    dynamics_weight_ = config_["qp_regularization"]["dynamics_weight"].as<double>();
    qddot_regularization_ = config_["qp_regularization"]["qddot"].as<double>();
    tau_regularization_ = config_["qp_regularization"]["tau"].as<double>();
    contact_regularization_ =
        config_["qp_regularization"]["contact_force"].as<double>();

    tasks_data_.at(Task::CoM).kp =
        MapVector(config_["com_task"]["kp"]);
    tasks_data_.at(Task::CoM).kd =
        MapVector(config_["com_task"]["kd"]);
    tasks_data_.at(Task::CoM).weight =
        config_["com_task"]["weight"].as<double>();

    tasks_data_.at(Task::BaseRotation).kp =
        MapVector(config_["base_rotation_task"]["kp"]);
    tasks_data_.at(Task::BaseRotation).kd =
        MapVector(config_["base_rotation_task"]["kd"]);
    tasks_data_.at(Task::BaseRotation).weight =
        config_["base_rotation_task"]["weight"].as<double>();

    tasks_data_.at(Task::JointPosture).weight =
        config_["joint_posture_task"]["weight"].as<double>();
    tasks_data_.at(Task::DoubleSupportContact).weight =
        tasks_data_.at(Task::CoM).weight;
  }

  void WbcWeight::CalculateTaskJacobian(RobotModel &robot_model)
  {
    for (Task task : active_tasks_)
    {
      switch (task)
      {
      case Task::DoubleSupportContact:
        DoubleSupportContactTask(robot_model);
        break;
      case Task::CoM:
        CoMTask(robot_model);
        break;
      case Task::BaseRotation:
        BaseRotationTask(robot_model);
        break;
      case Task::JointPosture:
        JointPostureTask(robot_model);
        break;
      default:
        throw std::runtime_error("[WbcWeight] Unknown active task.");
      }
    }

    num_all_tasks_ = 0;
    for (Task task : active_tasks_)
    {
      num_all_tasks_ += kTaskToTaskNum.at(task);
    }

    J_task_all_ = Eigen::MatrixXd::Zero(num_all_tasks_, kNumJoints + 6);
    b_task_all_ = Eigen::VectorXd::Zero(num_all_tasks_);

    int row = 0;
    for (Task task : active_tasks_)
    {
      const TaskData &task_data = tasks_data_.at(task);
      J_task_all_.block(row, 0, task_data.task_num, kNumJoints + 6) =
          task_data.J_task;
      b_task_all_.segment(row, task_data.task_num) = task_data.b_task;
      row += task_data.task_num;
    }
  }

  void WbcWeight::DoubleSupportContactTask(RobotModel &robot_model)
  {
    // 完整 6×(n+6) 雅可比：topRows(3)=线速度，bottomRows(3)=角速度
    // 约束双脚既不平移滑动，也不旋转翻转（面接触）
    const Eigen::MatrixXd J_full_left  = robot_model.GetFrameJ(support_frame_names_[0]);
    const Eigen::MatrixXd J_full_right = robot_model.GetFrameJ(support_frame_names_[1]);
    const Eigen::MatrixXd Jd_full_left  = robot_model.GetFrameJdot(support_frame_names_[0]);
    const Eigen::MatrixXd Jd_full_right = robot_model.GetFrameJdot(support_frame_names_[1]);

    Eigen::MatrixXd J_left(6, kNumJoints + 6), J_right(6, kNumJoints + 6);
    J_left.topRows(3)    = robot_model.R_HW * J_full_left.topRows(3);
    J_left.bottomRows(3) = robot_model.R_HW * J_full_left.bottomRows(3);
    J_right.topRows(3)    = robot_model.R_HW * J_full_right.topRows(3);
    J_right.bottomRows(3) = robot_model.R_HW * J_full_right.bottomRows(3);

    Eigen::MatrixXd Jd_left(6, kNumJoints + 6), Jd_right(6, kNumJoints + 6);
    Jd_left.topRows(3)    = robot_model.R_HW * Jd_full_left.topRows(3);
    Jd_left.bottomRows(3) = robot_model.R_HW * Jd_full_left.bottomRows(3);
    Jd_right.topRows(3)    = robot_model.R_HW * Jd_full_right.topRows(3);
    Jd_right.bottomRows(3) = robot_model.R_HW * Jd_full_right.bottomRows(3);

    J_contact_.resize(num_contact_tasks_, kNumJoints + 6);
    J_contact_.topRows(6)    = J_left;
    J_contact_.bottomRows(6) = J_right;
    Jdot_contact_.resize(num_contact_tasks_, kNumJoints + 6);
    Jdot_contact_.topRows(6)    = Jd_left;
    Jdot_contact_.bottomRows(6) = Jd_right;

    TaskData &task_data = tasks_data_.at(Task::DoubleSupportContact);
    task_data.J_task = J_contact_;
    task_data.Jdot_task_times_qdot = Jdot_contact_ * robot_model.qdot;
    task_data.x_actual.setZero();
    task_data.x_desired.setZero();
    task_data.xdot_actual.setZero();
    task_data.xdot_desired.setZero();
    task_data.Update();
  }

  void WbcWeight::CoMTask(RobotModel &robot_model)
  {
    pinocchio::jacobianCenterOfMass(robot_model.pino_model(), robot_model.pino_data(),
                                    robot_model.q_pin, true);

    const Eigen::MatrixXd J_left =
        robot_model.R_HW * robot_model.GetFrameJ(support_frame_names_[0]).topRows(3);
    const Eigen::MatrixXd J_right =
        robot_model.R_HW * robot_model.GetFrameJ(support_frame_names_[1]).topRows(3);
    const Eigen::MatrixXd Jdot_left =
        robot_model.R_HW * robot_model.GetFrameJdot(support_frame_names_[0]).topRows(3);
    const Eigen::MatrixXd Jdot_right =
        robot_model.R_HW * robot_model.GetFrameJdot(support_frame_names_[1]).topRows(3);

    const Eigen::Vector3d p_support_mid =
        0.5 * (robot_model.R_HW * robot_model.GetFramePlacement(support_frame_names_[0]) +
               robot_model.R_HW * robot_model.GetFramePlacement(support_frame_names_[1]));
    const Eigen::Vector3d v_support_mid =
        0.5 * (robot_model.R_HW * robot_model.GetFrameVelocity(support_frame_names_[0]) +
               robot_model.R_HW * robot_model.GetFrameVelocity(support_frame_names_[1]));

    TaskData &task_data = tasks_data_.at(Task::CoM);
    task_data.J_task = robot_model.R_HW * robot_model.pino_data().Jcom - 0.5 * (J_left + J_right);
    task_data.Jdot_task_times_qdot =
        -0.5 * (Jdot_left + Jdot_right) * robot_model.qdot;
    task_data.x_actual = robot_model.R_HW * robot_model.pino_data().com[0] - p_support_mid;
    task_data.xdot_actual = robot_model.R_HW * robot_model.pino_data().vcom[0] - v_support_mid;
    task_data.Update();
  }

  void WbcWeight::BaseRotationTask(RobotModel &robot_model)
  {
    const Eigen::MatrixXd J_base    = robot_model.GetJointJ(PinoJoints::root_joint);
    const Eigen::MatrixXd Jdot_base = robot_model.GetJointJdot(PinoJoints::root_joint);

    TaskData &task_data = tasks_data_.at(Task::BaseRotation);

    // 雅可比（不变）
    task_data.J_task = robot_model.R_HW * J_base.bottomRows(3);
    task_data.Jdot_task_times_qdot =
        robot_model.R_HW * Jdot_base.bottomRows(3) * robot_model.qdot;

    // 旋转矩阵：实际 & 期望（x_desired 存储 RPY，接口不变）
    const Eigen::Matrix3d R_act = robot_model.R_HB;
    const Eigen::Vector3d rpy_des = task_data.x_desired;
    const Eigen::Matrix3d R_des =
        RPYToRotationMatrix(rpy_des[0], rpy_des[1], rpy_des[2]);

    // SO(3) 姿态误差（量纲 rad，与角速度 ω 一致，避免欧拉角速率≠角速度的混用）
    // e = 0.5 * Σ R_act.col(i) × R_des.col(i)，指向"从实际旋转到期望"的方向
    Eigen::Vector3d error_rotation = Eigen::Vector3d::Zero();
    for (int i = 0; i < 3; ++i)
    {
      error_rotation += R_act.col(i).cross(R_des.col(i));
    }
    error_rotation *= 0.5;

    // 实际角速度（与 error_rotation 量纲一致）
    const Eigen::Vector3d omega_act =
        robot_model.R_HB *
        robot_model.pino_data().v[pinocchio::JointIndex(PinoJoints::root_joint)].angular();
    const Eigen::Vector3d omega_des = task_data.xdot_desired;

    // PD 控制律（手动计算，绕过 TaskData::Update() 的简单 RPY 相减）
    Eigen::VectorXd xddot_desired =
        task_data.kp.cwiseProduct(error_rotation) +
        task_data.kd.cwiseProduct(omega_des - omega_act);
    for (int i = 0; i < xddot_desired.size(); ++i)
    {
      xddot_desired[i] = std::clamp(xddot_desired[i], -500.0, 500.0);
    }
    task_data.b_task = xddot_desired - task_data.Jdot_task_times_qdot;

    // 保留 debug 读取（供 PublishDebug 中 x_actual/xdot_actual 话题使用）
    task_data.x_actual    = RotationMatrixToRPY(R_act);
    task_data.xdot_actual = omega_act;
    // 不调用 task_data.Update()
  }

  void WbcWeight::JointPostureTask(RobotModel &robot_model)
  {
    TaskData &task_data = tasks_data_.at(Task::JointPosture);
    task_data.J_task = Eigen::MatrixXd::Zero(kNumJoints, kNumJoints + 6);
    task_data.J_task.block(0, 6, kNumJoints, kNumJoints) =
        Eigen::MatrixXd::Identity(kNumJoints, kNumJoints);
    task_data.Jdot_task_times_qdot = Eigen::VectorXd::Zero(kNumJoints);
    task_data.x_actual = robot_model.q.segment(6, kNumJoints);
    task_data.xdot_actual = robot_model.qdot.segment(6, kNumJoints);
    task_data.Update();
  }

  void WbcWeight::BuildQpConstraints(const RobotModel &robot_model)
  {
    const int dof = kNumJoints + 6;
    const int num_variables = dof + kNumJoints + num_contact_tasks_;
    lb_ = Eigen::VectorXd::Constant(num_variables, -qpOASES::INFTY);
    ub_ = Eigen::VectorXd::Constant(num_variables, qpOASES::INFTY);

    for (int i = 0; i < dof; ++i)
    {
      lb_[i] = -200.0;
      ub_[i] = 200.0;
    }

    for (int i = 0; i < kNumJoints; ++i)
    {
      const double tau_limit = robot_model.joint_limits()[i].tau;
      lb_[dof + i] = -tau_limit;
      ub_[dof + i] = tau_limit;
    }

    // 每脚接触力排列：[fx, fy, fz, mx, my, mz]，共两脚 12 个变量
    const int num_contacts = 2;
    for (int i = 0; i < num_contacts; ++i)
    {
      const int offset = dof + kNumJoints + 6 * i;
      lb_[offset + 0] = -fz_max_;  ub_[offset + 0] = fz_max_;                        // fx
      lb_[offset + 1] = -fz_max_;  ub_[offset + 1] = fz_max_;                        // fy
      lb_[offset + 2] = 0.0;       ub_[offset + 2] = fz_max_;                        // fz ≥ 0
      lb_[offset + 3] = -foot_half_width_y_  * fz_max_;
      ub_[offset + 3] =  foot_half_width_y_  * fz_max_;                              // mx（CoP_y）
      lb_[offset + 4] = -foot_half_length_x_ * fz_max_;
      ub_[offset + 4] =  foot_half_length_x_ * fz_max_;                              // my（CoP_x）
      lb_[offset + 5] = -mu_yaw_ * fz_max_;
      ub_[offset + 5] =  mu_yaw_ * fz_max_;                                          // mz（偏航摩擦）
    }

    // Contact Wrench Cone：12 行约束/脚（摩擦锥 + ZMP + 偏航摩擦）
    // 接触力排列：[fx, fy, fz, mx, my, mz]
    Eigen::Matrix<double, 12, 6> Gf = Eigen::Matrix<double, 12, 6>::Zero();
    // 摩擦锥（平移）
    Gf(0, 0) = 1.0;  Gf(0, 2) = -mu_x_;    // fx - μx·fz ≤ 0
    Gf(1, 0) = -1.0; Gf(1, 2) = -mu_x_;    // -fx - μx·fz ≤ 0
    Gf(2, 1) = 1.0;  Gf(2, 2) = -mu_y_;    // fy - μy·fz ≤ 0
    Gf(3, 1) = -1.0; Gf(3, 2) = -mu_y_;    // -fy - μy·fz ≤ 0
    // 法向力
    Gf(4, 2) = -1.0;                        // -fz ≤ 0（fz ≥ 0）
    Gf(5, 2) = 1.0;                         // fz ≤ fz_max（ubA 对应行为 fz_max）
    // ZMP 约束（CoP 在脚底面积内）
    Gf(6, 2)  = -foot_half_length_x_; Gf(6, 4)  =  1.0;  // my - lx·fz ≤ 0
    Gf(7, 2)  = -foot_half_length_x_; Gf(7, 4)  = -1.0;  // -my - lx·fz ≤ 0
    Gf(8, 2)  = -foot_half_width_y_;  Gf(8, 3)  =  1.0;  // mx - ly·fz ≤ 0
    Gf(9, 2)  = -foot_half_width_y_;  Gf(9, 3)  = -1.0;  // -mx - ly·fz ≤ 0
    // 偏航摩擦
    Gf(10, 2) = -mu_yaw_; Gf(10, 5) =  1.0;              // mz - μz·fz ≤ 0
    Gf(11, 2) = -mu_yaw_; Gf(11, 5) = -1.0;              // -mz - μz·fz ≤ 0

    Ac_ = Eigen::MatrixXd::Zero(num_contacts * 12, num_variables);
    lbA_ = Eigen::VectorXd::Constant(num_contacts * 12, -qpOASES::INFTY);
    ubA_ = Eigen::VectorXd::Zero(num_contacts * 12);

    for (int i = 0; i < num_contacts; ++i)
    {
      const int row = 12 * i;
      const int col = dof + kNumJoints + 6 * i;
      Ac_.block(row, col, 12, 6) = Gf;
      ubA_.segment(row, 12) << 0.0, 0.0, 0.0, 0.0, 0.0, fz_max_,
                                0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
    }
  }

  void WbcWeight::QpSolver(const RobotModel &robot_model)
  {
    const int dof = kNumJoints + 6;
    const int num_variables = dof + kNumJoints + num_contact_tasks_;
    const int num_rows = dof + num_all_tasks_;

    BuildQpConstraints(robot_model);

    Eigen::MatrixXd A = Eigen::MatrixXd::Zero(num_rows, num_variables);
    Eigen::VectorXd b = Eigen::VectorXd::Zero(num_rows);
    Eigen::VectorXd weights = Eigen::VectorXd::Ones(num_rows);

    A.block(0, 0, dof, dof) = robot_model.M;
    A.block(0, dof, dof, kNumJoints) = -robot_model.S.transpose();
    A.block(0, dof + kNumJoints, dof, num_contact_tasks_) = -J_contact_.transpose();
    b.head(dof) = -robot_model.C - robot_model.G;
    weights.head(dof).setConstant(dynamics_weight_);

    int row = dof;
    for (Task task : active_tasks_)
    {
      const TaskData &task_data = tasks_data_.at(task);
      A.block(row, 0, task_data.task_num, dof) = task_data.J_task;
      b.segment(row, task_data.task_num) = task_data.b_task;
      weights.segment(row, task_data.task_num).setConstant(task_data.weight);
      row += task_data.task_num;
    }

    const Eigen::MatrixXd Q = weights.asDiagonal();
    Eigen::MatrixXd R = Eigen::MatrixXd::Zero(num_variables, num_variables);
    R.block(0, 0, dof, dof).diagonal().array() = qddot_regularization_;
    R.block(dof, dof, kNumJoints, kNumJoints).diagonal().array() =
        tau_regularization_;
    R.block(dof + kNumJoints, dof + kNumJoints, num_contact_tasks_,
            num_contact_tasks_)
        .diagonal()
        .array() = contact_regularization_;

    Eigen::MatrixXd H = A.transpose() * Q * A + R;
    H = 0.5 * (H + H.transpose());
    const Eigen::VectorXd g = -A.transpose() * Q * b;

    Eigen::MatrixXd H_qp = H.transpose();
    Eigen::MatrixXd Ac_qp = Ac_.transpose();

    qpOASES::QProblem qp(num_variables, static_cast<int>(Ac_.rows()));
    qpOASES::Options options;
    options.setToReliable();
    options.printLevel = qpOASES::PL_NONE;
    qp.setOptions(options);

    qpOASES::int_t nWSR = 200;
    const qpOASES::returnValue ret = qp.init(
        H_qp.data(), g.data(), Ac_qp.data(), lb_.data(), ub_.data(),
        lbA_.data(), ubA_.data(), nWSR);

    if (ret != qpOASES::SUCCESSFUL_RETURN)
    {
      const int qp_status = qpOASES::getSimpleStatus(ret, qpOASES::BT_TRUE);
      throw std::runtime_error("[WbcWeight] QP solve failed with status " +
                               std::to_string(qp_status));
    }

    std::vector<qpOASES::real_t> x_opt(num_variables, 0.0);
    qp.getPrimalSolution(x_opt.data());
    solve_ = Eigen::Map<Eigen::VectorXd>(x_opt.data(), num_variables);
    tau_ = solve_.segment(dof, kNumJoints);
    f_contact_ = solve_.segment(dof + kNumJoints, num_contact_tasks_);
  }

} // namespace robo
