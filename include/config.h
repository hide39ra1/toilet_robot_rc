#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#ifndef RUN_MODE
#define RUN_MODE 1
#endif
static_assert(RUN_MODE >= 0 && RUN_MODE <= 2, "Invalid RUN_MODE");

namespace rover {

constexpr std::size_t RC_COUNT = 6;
constexpr std::size_t MOTOR_COUNT = 4;
constexpr std::array<std::uint8_t, RC_COUNT> RC_PINS = {{4, 5, 6, 7, 8, 9}};

// 遮断器の無電圧補助接点。通電許可でGNDに閉じ、遮断・断線で開く。
constexpr std::uint8_t ESTOP_GPIO = 21;
constexpr bool ESTOP_VERIFIED = false;
constexpr bool RC_CHANNELS_VERIFIED = false;
constexpr bool RC_FAILSAFE_VERIFIED = false;
constexpr bool WHEEL_LAYOUT_VERIFIED = false;

struct MotorPins {
  std::uint8_t pwm;
  std::uint8_t dir;
  bool reversed;
};

constexpr std::array<MotorPins, MOTOR_COUNT> MOTOR_PINS = {{
  {10, 11, false}, {12, 13, true}, {14, 15, false}, {16, 17, true}
}};

constexpr bool validPinMap()
{
  std::array<bool, 49> used{};
  const auto registerPin = [&used](std::uint8_t pin) {
    if (pin >= used.size() || pin == 19 || pin == 20 || (pin >= 22 && pin <= 25) || used[pin]) {
      return false;
    }
    used[pin] = true;
    return true;
  };
  if (!registerPin(ESTOP_GPIO)) return false;
  for (auto pin : RC_PINS) {
    if (!registerPin(pin)) return false;
  }
  for (const auto &motor : MOTOR_PINS) {
    if (!registerPin(motor.pwm) || !registerPin(motor.dir)) return false;
  }
  return true;
}
static_assert(validPinMap(), "Invalid or duplicate GPIO in the rover pin map");

// FL・FR・RL・RR。x: 中心から前、y: 中心から右（mm）。
// rollingDeg: 論理正転で機体を押す方向（前が0度、右が90度）。
struct WheelLayout {
  float xMm;
  float yMm;
  float rollingDeg;
};

// 仮のX配置。前後・左右の車輪中心間を450 mmと仮定。
constexpr std::array<WheelLayout, MOTOR_COUNT> WHEEL_LAYOUT = {{
  { 225.0f, -225.0f,  45.0f},
  { 225.0f,  225.0f, -45.0f},
  {-225.0f, -225.0f, -45.0f},
  {-225.0f,  225.0f,  45.0f}
}};

struct AxisCalibration {
  std::uint16_t low;
  std::uint16_t center;
  std::uint16_t high;
  std::uint16_t deadband;
  bool reversed;
};

// CH2の候補範囲。送信機の通常の最小・最大と通信断出力を実機で照合する。
constexpr AxisCalibration CH1_AXIS{1000, 1500, 2000, 50, false};
constexpr AxisCalibration CH2_AXIS{1100, 1500, 1900, 50, false};
constexpr std::uint16_t RC_PULSE_MIN_US = 900;
constexpr std::uint16_t RC_PULSE_MAX_US = 2100;
constexpr std::uint16_t CH2_FAILSAFE_MIN_US = 950;
constexpr std::uint16_t CH2_FAILSAFE_MAX_US = 1050;
constexpr std::uint16_t CH2_VALID_MIN_US = 1080;
constexpr std::uint16_t CH2_VALID_MAX_US = 1920;
constexpr std::uint16_t SWITCH_LOW_MAX_US = 1300;
constexpr std::uint16_t SWITCH_HIGH_MIN_US = 1700;

constexpr bool validAxis(AxisCalibration axis, std::uint16_t low, std::uint16_t high)
{
  return low <= axis.low && axis.high <= high &&
         static_cast<int>(axis.center) - axis.deadband > axis.low &&
         static_cast<int>(axis.center) + axis.deadband < axis.high;
}
static_assert(validAxis(CH1_AXIS, RC_PULSE_MIN_US, RC_PULSE_MAX_US) &&
              validAxis(CH2_AXIS, CH2_VALID_MIN_US, CH2_VALID_MAX_US),
              "Invalid RC axis calibration");
static_assert(RC_PULSE_MIN_US <= CH2_FAILSAFE_MIN_US &&
              CH2_FAILSAFE_MIN_US <= CH2_FAILSAFE_MAX_US &&
              CH2_FAILSAFE_MAX_US < CH2_VALID_MIN_US && CH2_VALID_MAX_US <= RC_PULSE_MAX_US,
              "CH2 failsafe and operating ranges must be separated");
static_assert(RC_PULSE_MIN_US < SWITCH_LOW_MAX_US &&
              SWITCH_LOW_MAX_US < SWITCH_HIGH_MIN_US &&
              SWITCH_HIGH_MIN_US < RC_PULSE_MAX_US, "Invalid RC switch thresholds");

constexpr std::uint32_t RC_TIMEOUT_US = 150000;
constexpr std::uint32_t ARM_MAX_INPUT_AGE_US = 50000;
constexpr std::uint32_t ARM_STABLE_US = 100000;
constexpr std::uint8_t ARM_MIN_SAMPLES = 3;
constexpr std::uint32_t LOOP_GAP_US = 100000;
static_assert(ARM_MAX_INPUT_AGE_US < RC_TIMEOUT_US && ARM_MIN_SAMPLES > 1,
              "Invalid RC timing");

struct SpeedPreset {
  float forward;
  float sideways;
  float rotation;
};

constexpr SpeedPreset scaleSpeedPreset(const SpeedPreset &speed, float ratio)
{
  return {speed.forward * ratio, speed.sideways * ratio, speed.rotation * ratio};
}

constexpr float MANUAL_LOW_SPEED_RATIO = 0.80f;
constexpr SpeedPreset NORMAL_SPEED{0.18f, 0.18f, 0.18f};
constexpr SpeedPreset LOW_SPEED = scaleSpeedPreset(NORMAL_SPEED, MANUAL_LOW_SPEED_RATIO);
constexpr float HIGH_ROTATION_PWM = 0.80f;
constexpr float WHEEL_TEST_PWM = 0.10f;
constexpr float RAMP_PER_SEC = 2.0f;
// 機械的な停止時間は12V電源と車輪を使った確認後に調整する。
constexpr std::uint32_t REVERSAL_ZERO_US = 100000;
constexpr std::uint32_t MOTOR_PWM_FREQ = 20000;
constexpr std::uint8_t MOTOR_PWM_BITS = 10;
// Arduino-ESP32 4.0のledcWriteは2^resolutionを100%とする。
constexpr std::uint32_t PWM_FULL = 1UL << MOTOR_PWM_BITS;
constexpr std::uint32_t TEST_DURATION_MS = 1000;
constexpr std::uint32_t DEBUG_INTERVAL_MS = 200;

static_assert(LOW_SPEED.forward > 0.0f && LOW_SPEED.forward <= NORMAL_SPEED.forward &&
              LOW_SPEED.sideways > 0.0f && LOW_SPEED.sideways <= NORMAL_SPEED.sideways &&
              LOW_SPEED.rotation > 0.0f && LOW_SPEED.rotation <= NORMAL_SPEED.rotation &&
              NORMAL_SPEED.forward <= 1.0f && NORMAL_SPEED.sideways <= 1.0f &&
              NORMAL_SPEED.rotation <= 1.0f && WHEEL_TEST_PWM > 0.0f &&
              WHEEL_TEST_PWM <= 1.0f && RAMP_PER_SEC > 0.0f, "Invalid PWM limits");

}  // namespace rover
