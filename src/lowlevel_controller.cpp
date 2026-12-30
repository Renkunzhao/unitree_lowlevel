#include "unitree_lowlevel/lowlevel_controller.h"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <vector>
#include <yaml-cpp/yaml.h>

#include "unitree_lowlevel/adapter/r1_adapter.hpp"
#include "unitree_lowlevel/adapter/go2_adapter.hpp"
#include "unitree_lowlevel/adapter/g1_adapter.hpp"
#include "unitree_lowlevel/legged_hal.hpp"
#include <legged_base/Timer.h>
#include <legged_base/Utils.h>
#include <legged_base/Math.h>
#include <logger/CsvLogger.h>

// public

LowLevelController::LowLevelController() : rclcpp::Node("low_level_cmd_node") {
  gamepad_.smooth = 0.2;
  gamepad_.dead_zone = 0.5;
}

void LowLevelController::start(std::string config_file) {
  node_ = YAML::LoadFile(config_file);
  std::cout << "[LowLevelController] Load config from " << config_file << std::endl;
  ll_dt_ = node_["ll_dt"].as<double>();
  use_sim_timer_ = node_["use_sim_timer"].as<bool>();
  if (node_["enable_torque_clip"]) {
    enable_torque_clip_ = node_["enable_torque_clip"].as<bool>();
  }
  if (node_["gamepad_dead_zone"]) {
    const float dz = node_["gamepad_dead_zone"].as<float>();
    if (!std::isfinite(dz) || dz < 0.0f || dz >= 1.0f) {
      throw std::invalid_argument(
          "[LowLevelController] gamepad_dead_zone must be finite and in [0.0, 1.0).");
    }
    gamepad_.dead_zone = dz;
  }
  if (node_["gamepad_smooth"]) {
    const float sm = node_["gamepad_smooth"].as<float>();
    if (!std::isfinite(sm) || sm <= 0.0f || sm > 1.0f) {
      throw std::invalid_argument(
          "[LowLevelController] gamepad_smooth must be finite and in (0.0, 1.0].");
    }
    gamepad_.smooth = sm;
  }
  kp_ = legged_base::yamlToEigenVec(node_["kp"]);
  kd_ = legged_base::yamlToEigenVec(node_["kd"]);
  fix_stand_q_ = legged_base::yamlToEigenVec(node_["FixStand"]["q"]);
  fix_stand_kp_ = node_["FixStand"]["kp"]
                      ? legged_base::yamlToEigenVec(node_["FixStand"]["kp"])
                      : kp_;
  fix_stand_kd_ = node_["FixStand"]["kd"]
                      ? legged_base::yamlToEigenVec(node_["FixStand"]["kd"])
                      : kd_;

  // Load LeggedModel
  auto model_config_file = legged_base::getEnv("WORKSPACE") + "/" + node_["model_config_file"].as<std::string>();
  std::cout << "[LowLevelController] Load LeggedModel from " << model_config_file << std::endl;
  robot_model_.loadConfig(YAML::LoadFile(model_config_file));

  const auto check_dof_vec = [this](const Eigen::VectorXd& vec, const char* name) {
    if (static_cast<size_t>(vec.size()) != robot_model_.nJoints()) {
      throw std::invalid_argument(
          std::string("[LowLevelController] ") + name + " size (" +
          std::to_string(vec.size()) + ") does not match model nJoints (" +
          std::to_string(robot_model_.nJoints()) + ").");
    }
  };
  check_dof_vec(kp_, "kp");
  check_dof_vec(kd_, "kd");
  estop_kd_ = node_["estop_kd"] ? legged_base::yamlToEigenVec(node_["estop_kd"])
                                : Eigen::VectorXd::Constant(robot_model_.nJoints(), 3.0);
  check_dof_vec(estop_kd_, "estop_kd");
  if (!estop_kd_.allFinite() || estop_kd_.minCoeff() < 0.0) {
    throw std::invalid_argument("[LowLevelController] estop_kd must be finite and >= 0.");
  }
  check_dof_vec(fix_stand_q_, "FixStand.q");
  check_dof_vec(fix_stand_kp_, "FixStand.kp");
  check_dof_vec(fix_stand_kd_, "FixStand.kd");
  if (node_["PreIDLE"] && node_["PreIDLE"]["q"]) {
    check_dof_vec(legged_base::yamlToEigenVec(node_["PreIDLE"]["q"]), "PreIDLE.q");
  }

  // Adapter selection: prefer explicit YAML, else infer from model DoF.
  const std::string robot = node_["robot"] ? node_["robot"].as<std::string>() : std::string("auto");
  const std::string g1_calibration = legged_base::getEnv("WORKSPACE") +
                                     "/src/unitree_lowlevel/config/g1_calibration.yaml";
  if (robot == "g1") {
    legged_adapter_ = G1Adapter::fromCalibrationFile(g1_calibration);
  } else if (robot == "r1") {
    legged_adapter_ = R1Adapter::fromYaml(node_, robot_model_.nJoints());
  } else if (robot == "go2") {
    legged_adapter_ = std::make_unique<Go2Adapter>();
  } else {
    if (robot_model_.nJoints() == 24 || robot_model_.nJoints() == 26) {
      legged_adapter_ = R1Adapter::fromYaml(node_, robot_model_.nJoints());
    } else if (robot_model_.nJoints() > 12) {
      legged_adapter_ = G1Adapter::fromCalibrationFile(g1_calibration);
    } else {
      legged_adapter_ = std::make_unique<Go2Adapter>();
    }
  }
  const YAML::Node statistics = node_["statistics"];
  const bool lowstate_stats_enabled =
      statistics && statistics.IsMap() && statistics["lowstate_input"] &&
      statistics["lowstate_input"].as<bool>();
  legged_adapter_->setLowStateInputStatisticsEnabled(lowstate_stats_enabled);
  RCLCPP_INFO(get_logger(), "LowState input statistics are %s",
              lowstate_stats_enabled ? "enabled" : "disabled");
  legged_adapter_->setup(*this);
  jnt_cmd_.resizeZero(robot_model_.nJoints());
  
  // Initialize LeggedState
  des_state_.init(robot_model_.nJoints(), 
                  robot_model_.jointOrder(), 
                  robot_model_.contact3DofNames(), 
                  robot_model_.contact6DofNames());
  real_state_.init(robot_model_.nJoints(), 
                  robot_model_.jointOrder(), 
                  robot_model_.contact3DofNames(), 
                  robot_model_.contact6DofNames());
  robot_model_.creatPinoState(des_state_);
  robot_model_.creatPinoState(real_state_);

  initHighController();

  start_wall_ = std::chrono::steady_clock::now();

  /*loop publishing thread*/
  if (use_sim_timer_) {
    sim_timer_ = std::make_unique<legged_base::Timer>(int(ll_dt_ * 1000),  
        [this](int64_t) {
          update();
        }, legged_base::Timer::Mode::SlowSim);
  } else {
    sim_timer_ = std::make_unique<legged_base::Timer>(int(ll_dt_ * 1000),  
        [this](int64_t) {
          update();
        }, legged_base::Timer::Mode::Realtime);
  }
  sim_timer_->start_wall_timer();
}

void LowLevelController::eStop() {
  for (size_t j = 0; j < robot_model_.nJoints(); j++) {
    jnt_cmd_.q[j] = 0;
    jnt_cmd_.dq[j]  = 0;
    jnt_cmd_.kp[j]  = 0;
    jnt_cmd_.kd[j]  = estop_kd_[j];
    jnt_cmd_.tau[j]  = 0;
  }

  legged_adapter_->sendJointCmd(jnt_cmd_);
}

void LowLevelController::torqueClip(){
  if (!enable_torque_clip_) {
    return;
  }
  for (size_t j=0; j < robot_model_.nJoints(); ++j) {
    double tau_eff = jnt_cmd_.tau[j] + jnt_cmd_.kp[j] * (jnt_cmd_.q[j] - real_state_.joint_pos()[j]) + jnt_cmd_.kd[j] * (jnt_cmd_.dq[j] - real_state_.joint_vel()[j]);
    const double lim = robot_model_.tauMaxOrder()[j];
    const double tau_eff_clamped = std::clamp(tau_eff, -lim, lim);
    jnt_cmd_.tau[j] += (tau_eff_clamped - tau_eff);
    if (tau_eff_clamped!=tau_eff) {
      // std::cout << "[LowLevelController] Leg " << j << " torque out of range [" << tau_eff << "], applying clip." << std::endl;
    }
  }
}

void LowLevelController::switchControllerState() {
  motiontime_ = 0;
  init_state_ = real_state_;
  init_basePos_ = init_state_.base_pos();
  init_baseEulerZYX_ = init_state_.base_eulerZYX();
  init_com_ = robot_model_.com(init_state_.custom_state("q_pin"));
  init_qBase.resize(7);
  init_qBase << real_state_.base_pos(), real_state_.base_quat().coeffs();
  std::cout << "[LowLevelController]" 
            << "\ninit base pos: " << init_state_.base_pos().transpose() 
            << "\ninit com  pos: " << init_com_.transpose()
            << "\ninit base ori: " << init_state_.base_eulerZYX().transpose() 
            << std::endl; 
}

void LowLevelController::update() {
  auto start = std::chrono::steady_clock::now();
  legged_adapter_->logLowStateInputStatistics(get_logger(), start);

  motiontime_++;

  legged_adapter_->getGamePad(gamepad_);

  if (gamepad_.L2.pressed && gamepad_.B.on_press) {
    std::cout << "[LowLevelController] Estop start." << std::endl;
    safetyFlag = false;
  }
  if (gamepad_.select.pressed && gamepad_.start.on_press) {
    std::cout << "[LowLevelController] Estop end." << std::endl;
    current_state_ = RobotState::IDLE;
    safetyFlag = true;
  }

  // safefy check
  if (!safetyFlag) {
    eStop();
    return;
  }

  legged_adapter_->getLeggedState(real_state_);
  updateHighState();

  switch (current_state_) {
  case RobotState::IDLE: {
    for (size_t j = 0; j < robot_model_.nJoints(); j++) {
      jnt_cmd_.q[j]   = 0;
      jnt_cmd_.dq[j]  = 0;
      jnt_cmd_.kp[j]  = 0;
      jnt_cmd_.kd[j]  = 0;
      jnt_cmd_.tau[j] = 0;
    }

    // L2 + A -> FixStand
    if (gamepad_.L2.pressed && gamepad_.A.on_press) {
      std::cout << "[LowLevelController] L2 & A: FixStand..." << std::endl;
      switchControllerState();
      current_state_ = RobotState::FixStand;
    }
    break;
  }

  case RobotState::FixStand: {
    jnt_cmd_ = JointCommand::smoothInterp(motiontime_ / 500.,
                       fix_stand_q_,
                       init_state_.joint_pos(), fix_stand_kp_, fix_stand_kd_);

    // L2 + A -> PreIDLE
    if (gamepad_.L2.pressed && gamepad_.A.on_press) {
      std::cout << "[LowLevelController] L2 & A: PreIDLE..." << std::endl;
      switchControllerState();
      current_state_ = RobotState::PreIDLE;
      // START -> HIGH CONTROLLER
    } else if (gamepad_.start.on_press) {
      std::cout << "[LowLevelController] Start: Using High Controller..." << std::endl;
      switchControllerState();
      current_state_ = RobotState::HighController;
      resetHighController();
    }
    break;
  }

  case RobotState::PreIDLE: {
    jnt_cmd_ = JointCommand::smoothInterp(motiontime_ / 500.,
                          legged_base::yamlToEigenVec(node_["PreIDLE"]["q"]),
                          init_state_.joint_pos(), kp_, kd_);
    if (motiontime_/500.>=1) {
      switchControllerState();
      current_state_ = RobotState::IDLE;
    }
    break;
  }

  case RobotState::HighController: {
    updateHighController();

    // SELECT -> LOW CONTROLLER
    if (gamepad_.select.on_press) {
      std::cout << "[LowLevelController] Select: Using Low Controller..." << std::endl;
      switchControllerState();
      current_state_ = RobotState::FixStand;
    }
  } 
  break;
  }

  torqueClip();
  jnt_cmd_.log("jnt_cmd_");
  // jnt_cmd_.resizeZero(robot_model_.nJoints());
  legged_adapter_->sendJointCmd(jnt_cmd_);

  // 统计
  duration_ms_ = duration<double, std::milli>(steady_clock::now() - start).count();
  loop_cnt_++;
  double real_elapsed = duration<double>(steady_clock::now() - start_wall_).count();
  ave_freq_ = loop_cnt_/real_elapsed;

  log();
}

void LowLevelController::log(){
  CsvLogger& csvLogger = CsvLogger::getInstance();
  // csvLogger.update("sim_time", lowstate_msg_.tick*0.001);
  csvLogger.update("controller_time", loop_cnt_*ll_dt_);
  csvLogger.update("state", static_cast<int>(current_state_));
  csvLogger.update("loop_time", duration_ms_);
  csvLogger.update("ave_freq", ave_freq_);
  csvLogger.update("exec_freq", sim_timer_->exec_freq());

  real_state_.log("real_");
  if (legged_adapter_) {
    legged_adapter_->logHardwareDiagnostics(csvLogger);
  }
}
