#pragma once

#include "unitree_lowlevel/legged_hal.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>
#include <unitree_hg/msg/low_cmd.hpp>
#include <unitree_hg/msg/low_state.hpp>

#include "unitree_lowlevel/motor_crc.h"

class R1Adapter final : public ILeggedAdapter {
public:
  static constexpr const char* kTopicLowCmd = "lowcmd";
  static constexpr const char* kTopicLowState = "lowstate";
  static constexpr size_t kNumMotorSlots = 35;

  enum ModePR : uint8_t {
    PR = 0,  // Series pitch/roll ankle control (default)
    AB = 1   // Parallel A/B motor direct control
  };

  // Standard controller joint indices for R1 waist (legs occupy 0..11).
  // Note: R1 waist has 2 DoF ordered waist_roll (slot 12, +X) -> waist_yaw (slot 13, +Z);
  // there is NO waist_pitch joint (IDL slot 14 is unused).
  enum JointIdx : int {
    WAIST_ROLL = 12,
    WAIST_YAW = 13,
  };

  static constexpr int kIdlSlotWaistRoll = 12;
  static constexpr int kIdlSlotWaistYaw = 13;

  // Default 24-DOF layout matching unitree_rl_mjlab r1.xml & deploy.yaml (A5 5-DOF arms, no head):
  //   legs: 0..11, waist_roll: 12, waist_yaw: 13 (14 unused),
  //   left A5 arm: 15..19 (20..21 unused), right A5 arm: 22..26 (27..34 unused).
  static const std::vector<int>& defaultJointIdsMap24() {
    static const std::vector<int> kMap24 = {
        0,  1,  2,  3,  4,  5,
        6,  7,  8,  9,  10, 11,
        12, 13,
        15, 16, 17, 18, 19,
        22, 23, 24, 25, 26};
    return kMap24;
  }

  // Standard 26-DOF SDK layout (24-DOF + head_pitch=29, head_yaw=30).
  static const std::vector<int>& defaultJointIdsMap26() {
    static const std::vector<int> kMap26 = {
        0,  1,  2,  3,  4,  5,
        6,  7,  8,  9,  10, 11,
        12, 13,
        15, 16, 17, 18, 19,
        22, 23, 24, 25, 26,
        29, 30};
    return kMap26;
  }

  static void validateJointIdsMap(const std::vector<int>& joint_ids_map,
                                  size_t expected_dof = 0) {
    if (joint_ids_map.empty()) {
      throw std::invalid_argument("[R1Adapter] joint_ids_map must not be empty.");
    }
    if (joint_ids_map.size() > kNumMotorSlots) {
      throw std::invalid_argument(
          "[R1Adapter] joint_ids_map size (" + std::to_string(joint_ids_map.size()) +
          ") exceeds unitree_hg motor slot count (35).");
    }
    if (expected_dof > 0 && joint_ids_map.size() != expected_dof) {
      throw std::invalid_argument(
          "[R1Adapter] joint_ids_map size (" + std::to_string(joint_ids_map.size()) +
          ") does not match expected model DOF (" + std::to_string(expected_dof) + ").");
    }

    std::array<bool, kNumMotorSlots> seen{};
    for (size_t i = 0; i < joint_ids_map.size(); ++i) {
      const int slot = joint_ids_map[i];
      if (slot < 0 || slot >= static_cast<int>(kNumMotorSlots)) {
        throw std::invalid_argument(
            "[R1Adapter] joint_ids_map[" + std::to_string(i) + "] = " +
            std::to_string(slot) + " is outside valid IDL slot range [0, 34].");
      }
      const size_t slot_idx = static_cast<size_t>(slot);
      if (seen[slot_idx]) {
        throw std::invalid_argument(
            "[R1Adapter] duplicate IDL slot " + std::to_string(slot) +
            " in joint_ids_map.");
      }
      seen[slot_idx] = true;
    }
  }

  static void validateModePr(int mode_pr) {
    if (mode_pr != static_cast<int>(ModePR::PR) &&
        mode_pr != static_cast<int>(ModePR::AB)) {
      throw std::invalid_argument(
          "[R1Adapter] invalid mode_pr=" + std::to_string(mode_pr) +
          " (expected 0=PR or 1=AB).");
    }
  }

  R1Adapter()
      : joint_ids_map_(defaultJointIdsMap24()),
        mode_pr_(ModePR::PR) {}

  explicit R1Adapter(std::vector<int> joint_ids_map,
                     uint8_t mode_pr = ModePR::PR,
                     size_t expected_dof = 0) {
    setJointIdsMap(joint_ids_map, expected_dof);
    setModePr(mode_pr);
  }

  static std::unique_ptr<R1Adapter> fromYaml(const YAML::Node& node,
                                             size_t expected_dof = 0) {
    std::vector<int> joint_ids_map;
    if (node && node["joint_ids_map"]) {
      joint_ids_map = node["joint_ids_map"].as<std::vector<int>>();
    } else if (expected_dof == 26) {
      joint_ids_map = defaultJointIdsMap26();
    } else {
      joint_ids_map = defaultJointIdsMap24();
    }

    int mode_pr = static_cast<int>(ModePR::PR);
    if (node && node["mode_pr"]) {
      mode_pr = node["mode_pr"].as<int>();
    }
    validateModePr(mode_pr);

    return std::make_unique<R1Adapter>(
        std::move(joint_ids_map), static_cast<uint8_t>(mode_pr), expected_dof);
  }

  void setJointIdsMap(const std::vector<int>& joint_ids_map,
                      size_t expected_dof = 0) {
    validateJointIdsMap(joint_ids_map, expected_dof);
    std::scoped_lock lk(state_mtx_);
    joint_ids_map_ = joint_ids_map;
  }

  const std::vector<int>& jointIdsMap() const { return joint_ids_map_; }
  size_t numJoints() const { return joint_ids_map_.size(); }

  void setModePr(uint8_t mode_pr) {
    validateModePr(static_cast<int>(mode_pr));
    mode_pr_ = mode_pr;
  }

  uint8_t modePr() const { return mode_pr_; }
  uint8_t modeMachine() const {
    return mode_machine_.load(std::memory_order_relaxed);
  }

  // R1's primary IMU (lowstate.imu_state) is mounted in the pelvis frame (imu_in_pelvis_link,
  // identity rotation wrt pelvis). The kinematic chain from pelvis to torso_link (waist_yaw_link)
  // is waist_roll_joint (+X) followed by waist_yaw_joint (+Z), with NO waist_pitch joint.
  template <typename Scalar>
  static Eigen::Quaternion<Scalar> getTorsoQuatFromImuAndWaist(
      const Eigen::Quaternion<Scalar>& imu_quat_w,
      Scalar waist_roll,
      Scalar waist_yaw) {
    using Vec3 = Eigen::Matrix<Scalar, 3, 1>;
    return (imu_quat_w *
            Eigen::AngleAxis<Scalar>(waist_roll, Vec3::UnitX()) *
            Eigen::AngleAxis<Scalar>(waist_yaw, Vec3::UnitZ()))
        .normalized();
  }

  template <typename Scalar, typename Derived>
  static Eigen::Quaternion<Scalar> getTorsoQuatFromImuAndWaist(
      const Eigen::Quaternion<Scalar>& imu_quat_w,
      const Eigen::MatrixBase<Derived>& joint_pos) {
    static_assert(std::is_same_v<Scalar, typename Derived::Scalar>,
                  "imu_quat_w and joint_pos must have matching scalar types");
    if (joint_pos.size() <= WAIST_YAW) {
      throw std::invalid_argument(
          "[R1Adapter] joint_pos size must exceed WAIST_YAW (13) for torso kinematics.");
    }
    return getTorsoQuatFromImuAndWaist(
        imu_quat_w, joint_pos[WAIST_ROLL], joint_pos[WAIST_YAW]);
  }

  // Resolves waist_roll (IDL slot 12) and waist_yaw (IDL slot 13) through joint_ids_map_
  // so custom sparse layouts also compute accurate torso orientation.
  Eigen::Quaterniond computeTorsoQuat(
      const Eigen::Quaterniond& pelvis_quat_w,
      const Eigen::VectorXd& joint_pos) const {
    std::scoped_lock lk(state_mtx_);
    if (static_cast<size_t>(joint_pos.size()) != joint_ids_map_.size()) {
      throw std::invalid_argument(
          "[R1Adapter] computeTorsoQuat joint_pos size does not match joint_ids_map.");
    }
    double waist_roll = 0.0;
    double waist_yaw = 0.0;
    for (size_t i = 0; i < joint_ids_map_.size(); ++i) {
      if (joint_ids_map_[i] == kIdlSlotWaistRoll) {
        waist_roll = joint_pos[static_cast<Eigen::Index>(i)];
      } else if (joint_ids_map_[i] == kIdlSlotWaistYaw) {
        waist_yaw = joint_pos[static_cast<Eigen::Index>(i)];
      }
    }
    return getTorsoQuatFromImuAndWaist(pelvis_quat_w, waist_roll, waist_yaw);
  }

  void setup(rclcpp::Node& node) override {
    lowcmd_pub_ = node.create_publisher<unitree_hg::msg::LowCmd>(
        kTopicLowCmd, 10);

    lowstate_sub_ = node.create_subscription<unitree_hg::msg::LowState>(
        kTopicLowState, 10,
        [this](const unitree_hg::msg::LowState::SharedPtr msg) {
          this->onLowState(msg);
        });
  }

  bool buildLowCmd(const JointCommand& cmd,
                   unitree_hg::msg::LowCmd& msg) const {
    std::vector<int> map_copy;
    {
      std::scoped_lock lk(state_mtx_);
      map_copy = joint_ids_map_;
    }
    const Eigen::Index dof = static_cast<Eigen::Index>(map_copy.size());

    // Required dimensions: q / kp / kd must match configured DOF;
    // optional dq / tau must either be empty (filled with 0) or match DOF.
    if (cmd.q.size() != dof || cmd.kp.size() != dof || cmd.kd.size() != dof) {
      return false;
    }
    if ((cmd.dq.size() != 0 && cmd.dq.size() != dof) ||
        (cmd.tau.size() != 0 && cmd.tau.size() != dof)) {
      return false;
    }

    const Eigen::VectorXd dq =
        (cmd.dq.size() == dof) ? cmd.dq : Eigen::VectorXd::Zero(dof);
    const Eigen::VectorXd tau =
        (cmd.tau.size() == dof) ? cmd.tau : Eigen::VectorXd::Zero(dof);

    msg = unitree_hg::msg::LowCmd{};
    msg.mode_pr = mode_pr_;
    // Echo lowstate.mode_machine (matches official unitree_sdk2 R1 examples and
    // unitree_mujoco sim2sim where lowstate.mode_machine == 0).
    msg.mode_machine = mode_machine_.load(std::memory_order_relaxed);
    msg.reserve.fill(0);

    // Strictly zero every slot in 0..34 with mode = 0 first so unmapped slots
    // (e.g., slot 14, A7 wrists 20/21/27/28, head 29/30 in 24-DOF, and 31..34)
    // remain disabled with zero gains and targets.
    for (size_t s = 0; s < kNumMotorSlots; ++s) {
      auto& mc = msg.motor_cmd[s];
      mc.mode = 0;
      mc.q = 0.0f;
      mc.dq = 0.0f;
      mc.tau = 0.0f;
      mc.kp = 0.0f;
      mc.kd = 0.0f;
      mc.reserve = 0;
    }

    for (size_t i = 0; i < map_copy.size(); ++i) {
      const Eigen::Index idx = static_cast<Eigen::Index>(i);
      auto& mc = msg.motor_cmd[static_cast<size_t>(map_copy[i])];
      mc.mode = 1;
      mc.q = static_cast<float>(cmd.q[idx]);
      mc.dq = static_cast<float>(dq[idx]);
      mc.tau = static_cast<float>(tau[idx]);
      mc.kp = static_cast<float>(cmd.kp[idx]);
      mc.kd = static_cast<float>(cmd.kd[idx]);
      mc.reserve = 0;
    }

    get_crc(msg);
    return true;
  }

  void sendJointCmd(const JointCommand& cmd) override {
    if (!lowcmd_pub_) return;

    unitree_hg::msg::LowCmd msg;
    if (!buildLowCmd(cmd, msg)) {
      return;
    }
    lowcmd_pub_->publish(msg);
  }

  bool getLeggedState(LeggedState& out) override {
    std::scoped_lock lk(state_mtx_);
    if (!has_state_) return false;
    updateLeggedStateLocked(out);
    return true;
  }

  bool getGamePad(unitree::common::Gamepad& out) override {
    std::scoped_lock lk(state_mtx_);
    if (!has_state_) return false;
    unitree::common::REMOTE_DATA_RX rx{};
    std::memcpy(rx.buff, lowstate_msg_.wireless_remote.data(), 40);
    out.update(rx.RF_RX);
    return true;
  }

  void ingestLowState(const unitree_hg::msg::LowState& msg) {
    recordLowStateArrival(msg.tick);
    mode_machine_.store(msg.mode_machine, std::memory_order_relaxed);
    std::scoped_lock lk(state_mtx_);
    lowstate_msg_ = msg;
    has_state_ = true;
  }

private:
  void updateLeggedStateLocked(LeggedState& legged_state) const {
    const Eigen::Index dof = static_cast<Eigen::Index>(joint_ids_map_.size());
    if (legged_state.joint_pos().size() != dof) {
      throw std::invalid_argument(
          "[R1Adapter] LeggedState DOF (" +
          std::to_string(legged_state.joint_pos().size()) +
          ") does not match R1Adapter joint_ids_map size (" +
          std::to_string(dof) + ").");
    }

    // ===== Pelvis IMU (matches unitree_rl_mjlab R1 pelvis base observation frame) =====
    const double sgn = lowstate_msg_.imu_state.quaternion[0] < 0.0 ? -1.0 : 1.0;
    Eigen::Quaterniond quat_wxyz(
        sgn * static_cast<double>(lowstate_msg_.imu_state.quaternion[0]),
        sgn * static_cast<double>(lowstate_msg_.imu_state.quaternion[1]),
        sgn * static_cast<double>(lowstate_msg_.imu_state.quaternion[2]),
        sgn * static_cast<double>(lowstate_msg_.imu_state.quaternion[3]));
    if (quat_wxyz.squaredNorm() > 0.0) {
      legged_state.setBaseRotationFromQuaternion(quat_wxyz);
    } else {
      legged_state.setBaseRotationFromQuaternion(Eigen::Quaterniond::Identity());
    }

    legged_state.setBaseAngularVelocityB(Eigen::Vector3d(
        static_cast<double>(lowstate_msg_.imu_state.gyroscope[0]),
        static_cast<double>(lowstate_msg_.imu_state.gyroscope[1]),
        static_cast<double>(lowstate_msg_.imu_state.gyroscope[2])));

    // ===== Sparse IDL motor_state -> contiguous controller joint vector =====
    Eigen::VectorXd joint_pos(dof), joint_vel(dof), joint_tau(dof);
    for (size_t i = 0; i < joint_ids_map_.size(); ++i) {
      const Eigen::Index idx = static_cast<Eigen::Index>(i);
      const auto& ms = lowstate_msg_.motor_state[static_cast<size_t>(joint_ids_map_[i])];
      joint_pos[idx] = static_cast<double>(ms.q);
      joint_vel[idx] = static_cast<double>(ms.dq);
      joint_tau[idx] = static_cast<double>(ms.tau_est);
    }
    legged_state.setJointPos(joint_pos);
    legged_state.setJointVel(joint_vel);
    legged_state.setJointTau(joint_tau);
  }

  void onLowState(const unitree_hg::msg::LowState::SharedPtr msg) {
    if (!msg) return;
    ingestLowState(*msg);
  }

  std::vector<int> joint_ids_map_;
  uint8_t mode_pr_ = ModePR::PR;
  std::atomic<uint8_t> mode_machine_{0};

  rclcpp::Publisher<unitree_hg::msg::LowCmd>::SharedPtr lowcmd_pub_;
  rclcpp::Subscription<unitree_hg::msg::LowState>::SharedPtr lowstate_sub_;

  unitree_hg::msg::LowState lowstate_msg_{};

  mutable std::mutex state_mtx_;
  bool has_state_ = false;
};
