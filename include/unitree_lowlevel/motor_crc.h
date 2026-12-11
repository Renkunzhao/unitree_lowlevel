/*****************************************************************
 Copyright (c) 2020, Unitree Robotics.Co.Ltd. All rights reserved.
******************************************************************/

#ifndef _MOTOR_CRC_H_
#define _MOTOR_CRC_H_

#include <stdint.h>

#include <array>
#include <cstddef>
#include <cstring>

#include <unitree_hg/msg/low_cmd.hpp>

inline uint32_t crc32_core(uint32_t* ptr, uint32_t len) {
  uint32_t xbit = 0;
  uint32_t data = 0;
  uint32_t CRC32 = 0xFFFFFFFF;
  const uint32_t dwPolynomial = 0x04c11db7;
  for (uint32_t i = 0; i < len; i++) {
    xbit = 1 << 31;
    data = ptr[i];
    for (uint32_t bits = 0; bits < 32; bits++) {
      if (CRC32 & 0x80000000) {
        CRC32 <<= 1;
        CRC32 ^= dwPolynomial;
      } else
        CRC32 <<= 1;
      if (data & xbit) CRC32 ^= dwPolynomial;

      xbit >>= 1;
    }
  }
  return CRC32;
}

inline uint32_t get_crc(unitree_hg::msg::LowCmd& msg) {
  struct HgMotorCmd {
    uint8_t mode = 0;
    float q = 0.0f;
    float dq = 0.0f;
    float tau = 0.0f;
    float Kp = 0.0f;
    float Kd = 0.0f;
    uint32_t reserve = 0;
  };

  struct HgLowCmd {
    uint8_t modePr = 0;
    uint8_t modeMachine = 0;
    std::array<HgMotorCmd, 35> motorCmd{};
    std::array<uint32_t, 4> reserve{};
    uint32_t crc = 0;
  };

  static_assert(sizeof(HgMotorCmd) == 28,
                "unitree_hg MotorCmd binary layout must be 28 bytes");
  static_assert(sizeof(HgLowCmd) == 1004,
                "unitree_hg LowCmd binary layout must be 1004 bytes");

  HgLowCmd raw{};
  raw.modePr = msg.mode_pr;
  raw.modeMachine = msg.mode_machine;

  for (size_t i = 0; i < 35; ++i) {
    raw.motorCmd[i].mode = msg.motor_cmd[i].mode;
    raw.motorCmd[i].q = msg.motor_cmd[i].q;
    raw.motorCmd[i].dq = msg.motor_cmd[i].dq;
    raw.motorCmd[i].tau = msg.motor_cmd[i].tau;
    raw.motorCmd[i].Kp = msg.motor_cmd[i].kp;
    raw.motorCmd[i].Kd = msg.motor_cmd[i].kd;
    raw.motorCmd[i].reserve = msg.motor_cmd[i].reserve;
  }

  raw.reserve = msg.reserve;

  constexpr size_t kNumWords = sizeof(HgLowCmd) / sizeof(uint32_t);
  std::array<uint32_t, kNumWords> words{};
  std::memcpy(words.data(), &raw, sizeof(HgLowCmd));

  raw.crc = crc32_core(words.data(), static_cast<uint32_t>(kNumWords - 1));
  msg.crc = raw.crc;
  return raw.crc;
}

#endif
