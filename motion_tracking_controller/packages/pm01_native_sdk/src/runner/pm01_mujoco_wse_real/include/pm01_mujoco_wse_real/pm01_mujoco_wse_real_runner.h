#pragma once

#include <vector>

#include "basic/motion_runner.h"
#include "basic/runner_registry.h"
#include "pm01_mujoco_wse_real/wse_obs_registry.h"
#include "pm01_mujoco_wse_real_param/pm01_mujoco_wse_real_param.h"

#include "cnpy.h"
#include "math/mnn_model.h"
#include "parameter/global_config_initializer.h"

namespace runner {

class Pm01MujocoWseRealRunner : public MotionRunner {
 public:
  Pm01MujocoWseRealRunner(std::string_view name, const std::shared_ptr<data::DataStore>& data_store)
      : MotionRunner(name, data_store) {
    param_ = data::ParamManager::create<data::Pm01MujocoWseRealParam>();
  }
  ~Pm01MujocoWseRealRunner() = default;

  bool Enter() override;
  void Run() override;
  TransitionState TryExit() override;
  bool Exit() override;
  void End() override;
  void SetupContext() override;
  void TeardownContext() override;

 private:
  enum class Stage {
    kAlignToReferenceFirstFrame = 0,
    kHoldReferenceFirstFrame,
    kPolicyTracking,
  };

  void RunAlignmentStage();
  void RunHoldStage();
  void StartPolicyTracking();
  void CalculateObservation();
  void CalculateMotorCommand();
  void SendMotorCommand();
  void initHistoryBuffers();
  void fillObsContextConstantPart();
  void updateYawAlignmentForPolicyStart();
  void LogAlignmentBiasWarning() const;

  Eigen::MatrixXd npyFloatToMatrixXd(const cnpy::NpyArray& npy_array, int row_index = 0);

  int GetObservationDim(const std::string& name) const;
  int ComputeTotalObservationDim() const;

  std::shared_ptr<data::Pm01MujocoWseRealParam> param_;
  std::shared_ptr<const Eigen::MatrixXd> ref_joint_pos_all_;
  std::shared_ptr<const Eigen::MatrixXd> ref_joint_vel_all_;
  std::shared_ptr<const Eigen::MatrixXd> ref_body_quat_w_all_;
  cnpy::npz_t trajectory_npz_;
  int max_policy_step_ = 0;

  std::unique_ptr<math::MNNModel> mlp_net_;
  Eigen::VectorXd mlp_net_observation_vec_;
  std::shared_ptr<Eigen::VectorXd> mlp_net_action_;
  std::vector<Eigen::MatrixXd> observation_history_buffers_;

  pm01_wse_obs::ObsContext obs_ctx_;

  Stage stage_ = Stage::kAlignToReferenceFirstFrame;
  bool is_first_policy_observation_ = true;
  int policy_step_ = 0;

  std::shared_ptr<Eigen::VectorXi> policy2deploy_joint_idx_;
  std::shared_ptr<Eigen::VectorXd> default_joint_q_;
  Eigen::VectorXd q_real_;
  Eigen::VectorXd qd_real_;
  Eigen::VectorXd q_des_;
  Eigen::VectorXd qd_des_;
  Eigen::VectorXd tau_ff_des_;
  Eigen::VectorXd joint_kp_;
  Eigen::VectorXd joint_kd_;
  Eigen::VectorXd action_scale_;

  Eigen::VectorXd q_init_align_;
  Eigen::VectorXd q_goal_align_;
  int align_iter_ = 0;
  int hold_iterations_remaining_ = 0;
  double alignment_duration_ = 0.0;

  Eigen::Matrix3d ref_init_yaw_rot_;
  Eigen::Matrix3d body_init_yaw_rot_;
};

}  // namespace runner

REGISTER_RUNNER(Pm01MujocoWseRealRunner, "pm01_mujoco_wse_real_runner", kMotion)
