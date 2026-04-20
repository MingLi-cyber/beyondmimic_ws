#pragma once

#include "basic/motion_runner.h"
#include "basic/runner_registry.h"
#include "cnpy.h"
#include "global_options_param/global_options_param.h"
#include "ready_param/ready_param.h"

namespace runner {

class ReadyRunner : public MotionRunner {
 public:
  ReadyRunner(std::string_view name, const std::shared_ptr<data::DataStore>& data_store)
      : MotionRunner(name, data_store) {
    param_ = data::ParamManager::create<data::ReadyParam>();
    global_options_param_ = data::ParamManager::create<data::GlobalOptionsParam>();
  }
  ~ReadyRunner() = default;

  bool Enter() override;
  void Run() override;
  TransitionState TryExit() override;
  bool Exit() override;
  void End() override;
  void SetupContext() override;
  void TeardownContext() override;

 private:
  bool CheckJointPositionBias();
  Eigen::MatrixXd npyFloatToMatrixXd(const cnpy::NpyArray& npy_array, int row_index = 0);

  std::shared_ptr<data::ReadyParam> param_;
  std::shared_ptr<data::GlobalOptionsParam> global_options_param_;

  std::shared_ptr<Eigen::VectorXi> policy2deploy_joint_idx_;

  Eigen::VectorXd q_init_;
  Eigen::VectorXd q_goal_;
  Eigen::VectorXd q_cmd_;
  Eigen::VectorXd qd_cmd_;
  Eigen::VectorXd kp_;
  Eigen::VectorXd kd_;
  Eigen::VectorXd tau_ff_cmd_;

  int iter_ = 0;
  double duration_ = 0.0;
};

}  // namespace runner

REGISTER_RUNNER(ReadyRunner, "ready_runner", kMotion)
