#pragma once

#include <cmath>
#include <optional>
#include "rc_control.h"

namespace rover {

using WheelMix = std::array<Motion, MOTOR_COUNT>;
using WheelValues = std::array<float, MOTOR_COUNT>;

inline float determinant(const Motion &a, const Motion &b, const Motion &c)
{
  return a.vx * (b.vy * c.wz - b.wz * c.vy)
       - a.vy * (b.vx * c.wz - b.wz * c.vx)
       + a.wz * (b.vx * c.vy - b.vy * c.vx);
}

inline bool calculateWheelMix(const std::array<WheelLayout, MOTOR_COUNT> &layout, WheelMix &mix)
{
  float maxRadius = 0.0f;
  for (const auto &wheel : layout) {
    const float radius = std::hypot(wheel.xMm, wheel.yMm);
    if (!std::isfinite(radius) || radius <= 0.0f || !std::isfinite(wheel.rollingDeg)) return false;
    maxRadius = std::max(maxRadius, radius);
  }

  constexpr float radPerDeg = 0.01745329252f;
  for (std::size_t index = 0; index < MOTOR_COUNT; ++index) {
    const auto &wheel = layout[index];
    const float angle = wheel.rollingDeg * radPerDeg;
    const float forward = std::cos(angle);
    const float right = std::sin(angle);
    // 前が+x、右が+y。時計回りの速度ベクトルは(-y, +x)。
    mix[index] = {forward, right, -(wheel.yMm / maxRadius) * forward + (wheel.xMm / maxRadius) * right};
  }

  for (std::size_t omitted = 0; omitted < MOTOR_COUNT; ++omitted) {
    const auto &a = mix[(omitted + 1) % MOTOR_COUNT];
    const auto &b = mix[(omitted + 2) % MOTOR_COUNT];
    const auto &c = mix[(omitted + 3) % MOTOR_COUNT];
    if (std::abs(determinant(a, b, c)) > 0.01f) return true;
  }
  return false;
}

inline float speedLimit(const SpeedPreset &speed)
{
  return std::max({speed.forward, speed.sideways, speed.rotation});
}

inline SpeedPreset manualSpeedForMotion(SpeedPreset speed, const Motion &motion, bool speedHigh)
{
  if (motion.wz != 0.0f) {
    speed.rotation = HIGH_ROTATION_PWM;
    if (motion.vx == 0.0f && motion.vy == 0.0f) {
      // 純粋な旋回では、前後・横移動の上限を混ぜない。
      speed = {0.0f, 0.0f, speed.rotation};
    }
  }
  return speedHigh ? speed : scaleSpeedPreset(speed, MANUAL_LOW_SPEED_RATIO);
}

inline WheelValues wheelTargets(const WheelMix &mix, const Motion &motion, const SpeedPreset &speed,
                                bool normalizeTranslation = false)
{
  WheelValues result{};
  const float cap = speedLimit(speed);
  float forwardProjection = 1.0f;
  float sidewaysProjection = 1.0f;
  if (normalizeTranslation) {
    float peakForward = 0.0f;
    float peakSideways = 0.0f;
    for (const auto &axes : mix) {
      peakForward = std::max(peakForward, std::abs(axes.vx));
      peakSideways = std::max(peakSideways, std::abs(axes.vy));
    }
    if (peakForward > 0.0f) forwardProjection = peakForward;
    if (peakSideways > 0.0f) sidewaysProjection = peakSideways;
  }
  float peak = cap;
  for (std::size_t wheel = 0; wheel < result.size(); ++wheel) {
    const auto &axes = mix[wheel];
    result[wheel] = (axes.vx / forwardProjection) * motion.vx * speed.forward +
                    (axes.vy / sidewaysProjection) * motion.vy * speed.sideways +
                    axes.wz * motion.wz * speed.rotation;
    peak = std::max(peak, std::abs(result[wheel]));
  }
  for (auto &value : result) value *= cap / peak;
  return result;
}

class ManualDrive {
public:
  RcState update(const RcInput &input, const Motion &motion, bool interlocksOk, std::uint64_t nowUs)
  {
    if (input.fault != InputFault::None) return waitForCenter(RcState::InputFault);
    if (!interlocksOk) return waitForCenter(RcState::Interlock);
    // 起動時にCH3がONでも、最初にOFFを受信するまでは低出力を使う。
    if (input.freshForArm && !input.speedHigh) seenLowSpeed_ = true;

    const bool requested = motion.vx != 0.0f || motion.vy != 0.0f || motion.wz != 0.0f;
    if (phase_ == Phase::Running) {
      if (requested) return RcState::Armed;
      // 正常な中立では出力を止め、走行許可は維持する。
      phase_ = input.sticksCentered() ? Phase::Ready : Phase::WaitingForCenter;
    }
    if (phase_ == Phase::Ready && input.freshForArm) {
      if (requested) phase_ = Phase::Running;
      return RcState::Armed;
    }

    // 起動時や走行許可を失ったあとは、入力が中央で安定するまで待つ。
    if (!input.freshForArm || !input.sticksCentered()) return waitForCenter(RcState::WaitArm);
    if (phase_ != Phase::Centering) {
      centeredSinceUs_ = nowUs;
      phase_ = Phase::Centering;
    }
    if (nowUs - centeredSinceUs_ < ARM_STABLE_US) return RcState::WaitArm;
    phase_ = Phase::Ready;
    return RcState::Armed;
  }

  bool driving() const { return phase_ == Phase::Running; }
  bool highSpeedSelected(const RcInput &input) const { return seenLowSpeed_ && input.speedHigh; }

private:
  enum class Phase : std::uint8_t { WaitingForCenter, Centering, Ready, Running };

  RcState waitForCenter(RcState state)
  {
    phase_ = Phase::WaitingForCenter;
    return state;
  }

  Phase phase_ = Phase::WaitingForCenter;
  bool seenLowSpeed_ = false;
  std::uint64_t centeredSinceUs_ = 0;
};

class WheelRamp {
public:
  void stop(std::uint64_t nowUs)
  {
    if (output_ != 0.0f) zeroSince_ = nowUs;
    output_ = 0.0f;
  }

  float update(float target, float cap, float dt, std::uint64_t nowUs,
               std::optional<float> rampPerSec = RAMP_PER_SEC)
  {
    const int targetSign = sign(target);
    const bool reversing = targetSign != 0 && previousSign_ != 0 && targetSign != previousSign_;
    if (reversing && (output_ != 0.0f || nowUs - zeroSince_ < REVERSAL_ZERO_US)) target = 0.0f;

    float next = target;
    if (rampPerSec) {
      const float rate = reversing && output_ != 0.0f ? RAMP_PER_SEC : *rampPerSec;
      const float maxChange = rate * dt;
      next = output_ + std::clamp(target - output_, -maxChange, maxChange);
    }
    next = std::clamp(next, -cap, cap);

    if (next == 0.0f) {
      stop(nowUs);
    } else {
      output_ = next;
      previousSign_ = sign(next);
    }
    return output_;
  }

private:
  static int sign(float value) { return (value > 0.0f) - (value < 0.0f); }

  float output_ = 0.0f;
  int previousSign_ = 0;
  std::uint64_t zeroSince_ = 0;
};

enum class ConsoleCommand : std::int8_t {
  None = -1, Stop = 0, FrontLeft = 1, FrontRight = 2, RearLeft = 3, RearRight = 4
};

class WheelConsoleInput {
public:
  ConsoleCommand push(char byte)
  {
    if (byte == '\r' || byte == '\n') {
      const auto command = digit_ && !invalid_ ? static_cast<ConsoleCommand>(digit_ - '0')
                                               : ConsoleCommand::None;
      reset();
      return command;
    }
    if (!invalid_ && !digit_ && byte >= '0' && byte <= '4') digit_ = byte;
    else invalid_ = true;
    return ConsoleCommand::None;
  }

  void reset() { digit_ = 0; invalid_ = false; }

private:
  char digit_ = 0;
  bool invalid_ = false;
};

}  // namespace rover
