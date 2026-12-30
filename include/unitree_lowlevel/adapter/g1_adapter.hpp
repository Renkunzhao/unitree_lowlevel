
#pragma once
#include "unitree_lowlevel/legged_hal.hpp"

#include <cmath>
#include <filesystem>
#include <iostream>
#include <mutex>
#include <stdexcept>
#include <string>

#include <yaml-cpp/yaml.h>

#include <unitree_hg/msg/low_cmd.hpp>
#include <unitree_hg/msg/low_state.hpp>

#include "unitree_lowlevel/motor_crc.h"
#include <legged_base/Math.h>   // legged_base::sgn

class G1Adapter final : public ILeggedAdapter {

  #define TOPIC_LOWCMD "lowcmd"
  #define TOPIC_LOWSTATE "lowstate"
  #define N_JOINTS 29

  enum ModePR { PR = 0, AB = 1 };
  enum ModeMachine { Dof23 = 4, Dof29 = 5, Dof27 = 6 };

  enum JointIdx {
    WAIST_YAW = 12,
    WAIST_PITCH = 13,
    WAIST_ROLL = 14,
  };

public:
  G1Adapter() {};
  explicit G1Adapter(const Eigen::Quaterniond& imu_correction)
      : imu_correction_(imu_correction.normalized()) {}

  // The attitude reported by the pelvis IMU of a robot can be off by a constant angle. A
  // calibration file on that robot corrects it for every policy. Without the file, as in
  // simulation, nothing changes.
  static std::unique_ptr<G1Adapter> fromCalibrationFile(const std::string& path) {
    if (!std::filesystem::exists(path)) {
      std::cout << "[G1Adapter] No calibration file, IMU attitude used as reported: " << path
                << std::endl;
      return std::make_unique<G1Adapter>();
    }
    const YAML::Node deg = YAML::LoadFile(path)["imu_correction_deg"];
    const double roll = deg["roll"].as<double>();
    const double pitch = deg["pitch"].as<double>();
    if (!(std::abs(roll) <= 5.0 && std::abs(pitch) <= 5.0)) {
      throw std::runtime_error("[G1Adapter] imu_correction_deg must stay within 5 deg: " + path);
    }
    std::cout << "[G1Adapter] IMU attitude corrected by roll " << roll << " deg, pitch " << pitch
              << " deg, from " << path << std::endl;
    return std::make_unique<G1Adapter>(imuCorrection(roll, pitch));
  }

  // Rotation from the true pelvis frame to the frame that the IMU reports: true = reported * this.
  static Eigen::Quaterniond imuCorrection(double roll_deg, double pitch_deg) {
    constexpr double kDeg = M_PI / 180.0;
    return Eigen::AngleAxisd(pitch_deg * kDeg, Eigen::Vector3d::UnitY()) *
           Eigen::AngleAxisd(roll_deg * kDeg, Eigen::Vector3d::UnitX());
  }

  // Since G1 imu is installed on pelvis, this function calculates torso quaternion from it and waist joint angles.
  static Eigen::Quaternionf getTorsoQuatFromImuAndWaist(
      const Eigen::Quaternionf& imu_quat_w,
      const Eigen::VectorXf& joint_pos) {
    Eigen::Quaternionf torso_quat = imu_quat_w
        * Eigen::AngleAxisf(joint_pos[WAIST_YAW], Eigen::Vector3f::UnitZ())
        * Eigen::AngleAxisf(joint_pos[WAIST_PITCH], Eigen::Vector3f::UnitX())
        * Eigen::AngleAxisf(joint_pos[WAIST_ROLL], Eigen::Vector3f::UnitY());
    return torso_quat;
  }

  void setup(rclcpp::Node &node) override {
    lowcmd_pub_ = node.create_publisher<unitree_hg::msg::LowCmd>(
        TOPIC_LOWCMD, 10);

    lowstate_sub_ = node.create_subscription<unitree_hg::msg::LowState>(
        TOPIC_LOWSTATE, 10,
        [this](const unitree_hg::msg::LowState::SharedPtr msg) {
          this->onLowState(msg);
        });
  }

  void sendJointCmd(const JointCommand& cmd) override {
    if (!lowcmd_pub_) return;

    // 必要维度检查：q/kp/kd 必须匹配 dof
    if (cmd.q.size() != N_JOINTS) return;
    if (cmd.kp.size() != N_JOINTS) return;
    if (cmd.kd.size() != N_JOINTS) return;

    // dq/tau 可选：为空就补 0
    const Eigen::VectorXd dq  = (cmd.dq.size()  == N_JOINTS) ? cmd.dq  : Eigen::VectorXd::Zero(N_JOINTS);
    const Eigen::VectorXd tau = (cmd.tau.size() == N_JOINTS) ? cmd.tau : Eigen::VectorXd::Zero(N_JOINTS);

    unitree_hg::msg::LowCmd msg;
    msg.mode_pr = ModePR::PR;
    msg.mode_machine = ModeMachine::Dof29;
    for (int i = 0; i < N_JOINTS; ++i) {
      msg.motor_cmd[i].mode = 1;
      msg.motor_cmd[i].q   = cmd.q[i];
      msg.motor_cmd[i].dq  = dq[i];
      msg.motor_cmd[i].kp  = cmd.kp[i];
      msg.motor_cmd[i].kd  = cmd.kd[i];
      msg.motor_cmd[i].tau = tau[i];
    }

    // 如需 CRC：打开下一行
    get_crc(msg);

    lowcmd_pub_->publish(msg);
  }

  bool getLeggedState(LeggedState& out) override {
    // std::scoped_lock lk(state_mtx_);
    if (!has_state_) return false;
    updateLeggedState(out);
    return true;
  }

  bool getGamePad(unitree::common::Gamepad& out) override {
    // std::scoped_lock lk(state_mtx_);
    if (!has_state_) return false;
    unitree::common::REMOTE_DATA_RX rx;
    memcpy(rx.buff, lowstate_msg_.wireless_remote.data(), 40);  // NOLINT
    out.update(rx.RF_RX);
    return true;
  }

private:
  void updateLeggedState(LeggedState& legged_state) {
    // ===== IMU =====
    const double sgn = legged_base::sgn(lowstate_msg_.imu_state.quaternion[0]);
    Eigen::Quaterniond quat_wxyz(
      sgn * lowstate_msg_.imu_state.quaternion[0],
      sgn * lowstate_msg_.imu_state.quaternion[1],
      sgn * lowstate_msg_.imu_state.quaternion[2],
      sgn * lowstate_msg_.imu_state.quaternion[3]);
    legged_state.setBaseRotationFromQuaternion(quat_wxyz * imu_correction_);

    legged_state.setBaseAngularVelocityB(Eigen::Vector3d(
      lowstate_msg_.imu_state.gyroscope[0],
      lowstate_msg_.imu_state.gyroscope[1],
      lowstate_msg_.imu_state.gyroscope[2]));

    // ===== joints =====
    Eigen::VectorXd joint_pos(N_JOINTS), joint_vel(N_JOINTS), joint_tau(N_JOINTS);
    for (int i = 0; i < N_JOINTS; ++i) {
      joint_pos[i] = lowstate_msg_.motor_state[i].q;
      joint_vel[i] = lowstate_msg_.motor_state[i].dq;
      joint_tau[i] = lowstate_msg_.motor_state[i].tau_est;
    }
    legged_state.setJointPos(joint_pos);
    legged_state.setJointVel(joint_vel);
    legged_state.setJointTau(joint_tau);
  }

  void onLowState(const unitree_hg::msg::LowState::SharedPtr msg) {
    recordLowStateArrival(msg->tick);
    // std::scoped_lock lk(state_mtx_);
    lowstate_msg_ = *msg;
    has_state_ = true;
    // std::cout << "[G1Adapter] onLowState: Lowstate msg received.\n";
  }

  rclcpp::Publisher<unitree_hg::msg::LowCmd>::SharedPtr lowcmd_pub_;
  rclcpp::Subscription<unitree_hg::msg::LowState>::SharedPtr lowstate_sub_;

  unitree_hg::msg::LowState lowstate_msg_;
  Eigen::Quaterniond imu_correction_ = Eigen::Quaterniond::Identity();

  mutable std::mutex state_mtx_;
  bool has_state_ = false;
};
