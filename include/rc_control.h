#pragma once

#include <algorithm>
#include "config.h"

namespace rover {

struct RcSample {
  std::uint64_t timeUs = 0;
  std::uint16_t pulseUs = 0;
  bool seen = false;
};
using RcSamples = std::array<RcSample, RC_COUNT>;

struct Motion {
  float vx = 0.0f;
  float vy = 0.0f;
  float wz = 0.0f;
};

enum class InputFault : std::uint8_t { None, Missing, Stale, PulseRange, FailsafeCh2, Ch2Range, SwitchRange };
enum class RcState : std::uint8_t { InputFault, Interlock, Disabled, WaitArm, Armed };
enum class Switch : std::uint8_t { Invalid, Off, On };

struct RcInput {
  InputFault fault = InputFault::None;
  std::uint8_t faultChannel = 0;  // 1始まり。0は異常なし。
  std::uint16_t faultPulse = 0;
  std::uint64_t faultAgeUs = 0;
  float forward = 0.0f;
  float horizontal = 0.0f;
  bool speedHigh = false;
  bool enable = false;
  bool rotationHeld = false;
  std::uint64_t enableSampleUs = 0;
  bool freshForArm = false;

  bool sticksCentered() const
  {
    return forward == 0.0f && horizontal == 0.0f;
  }

  bool neutral() const { return sticksCentered() && !rotationHeld; }
};

inline bool inRange(std::uint16_t value, std::uint16_t low, std::uint16_t high)
{
  return value >= low && value <= high;
}

inline Switch readSwitch(std::uint16_t value)
{
  if (value <= SWITCH_LOW_MAX_US) return Switch::Off;
  if (value >= SWITCH_HIGH_MIN_US) return Switch::On;
  return Switch::Invalid;
}

inline float decodeAxis(std::uint16_t pulse, const AxisCalibration &axis)
{
  const int delta = static_cast<int>(pulse) - axis.center;
  if (delta >= -static_cast<int>(axis.deadband) && delta <= axis.deadband) return 0.0f;
  const float value = delta > 0
    ? static_cast<float>(delta - axis.deadband) / (axis.high - axis.center - axis.deadband)
    : static_cast<float>(delta + axis.deadband) / (axis.center - axis.low - axis.deadband);
  const float limited = std::clamp(value, -1.0f, 1.0f);
  return axis.reversed ? -limited : limited;
}

inline RcInput decodeReceiver(const RcSamples &samples, std::uint64_t nowUs, bool useEnableSwitch = true)
{
  RcInput input;
  input.freshForArm = true;
  const auto setFault = [&](InputFault fault, std::size_t index) {
    const auto &sample = samples[index];
    input.fault = fault;
    input.faultChannel = static_cast<std::uint8_t>(index + 1);
    input.faultPulse = sample.pulseUs;
    input.faultAgeUs = sample.seen ? nowUs - sample.timeUs : 0;
    return input;
  };

  // CH6 は予備。パルスはログに残し、走行の成立条件には含めない。
  constexpr std::array<std::size_t, 5> driveChannels{{0, 1, 2, 3, 4}};
  for (const auto index : driveChannels) {
    if (!useEnableSwitch && index == 3) continue;
    const auto &sample = samples[index];
    if (!sample.seen) return setFault(InputFault::Missing, index);
    if (nowUs - sample.timeUs >= RC_TIMEOUT_US) return setFault(InputFault::Stale, index);
    if (nowUs - sample.timeUs > ARM_MAX_INPUT_AGE_US) input.freshForArm = false;
  }

  const auto ch2 = samples[1].pulseUs;
  if (inRange(ch2, CH2_FAILSAFE_MIN_US, CH2_FAILSAFE_MAX_US)) {
    return setFault(InputFault::FailsafeCh2, 1);
  }
  if (!inRange(ch2, CH2_VALID_MIN_US, CH2_VALID_MAX_US)) {
    return setFault(InputFault::Ch2Range, 1);
  }

  for (const auto index : driveChannels) {
    if (!useEnableSwitch && index == 3) continue;
    if (!inRange(samples[index].pulseUs, RC_PULSE_MIN_US, RC_PULSE_MAX_US)) {
      return setFault(InputFault::PulseRange, index);
    }
    if (index >= 2 && readSwitch(samples[index].pulseUs) == Switch::Invalid) {
      return setFault(InputFault::SwitchRange, index);
    }
  }

  input.speedHigh = readSwitch(samples[2].pulseUs) == Switch::On;
  if (useEnableSwitch) {
    input.enable = readSwitch(samples[3].pulseUs) == Switch::On;
    input.enableSampleUs = samples[3].timeUs;
  }
  input.rotationHeld = readSwitch(samples[4].pulseUs) == Switch::On;
  input.forward = decodeAxis(ch2, CH2_AXIS);
  input.horizontal = decodeAxis(samples[0].pulseUs, CH1_AXIS);
  return input;
}

class HorizontalControl {
public:
  Motion update(const RcInput &input)
  {
    if (input.fault != InputFault::None) {
      rotationWasHeld_ = false;
      waitingForCenter_ = false;
      return {};
    }

    // 旋回中にCH5をOFFにした場合、残っているCH1の入力で横移動しない。
    if (input.horizontal == 0.0f) {
      waitingForCenter_ = false;
    } else if (rotationWasHeld_ && !input.rotationHeld) {
      waitingForCenter_ = true;
    }
    rotationWasHeld_ = input.rotationHeld;

    if (waitingForCenter_) return {input.forward, 0.0f, 0.0f};
    if (input.rotationHeld) return {input.forward, 0.0f, input.horizontal};
    return {input.forward, input.horizontal, 0.0f};
  }

  bool waitingForCenter() const { return waitingForCenter_; }

private:
  bool rotationWasHeld_ = false;
  bool waitingForCenter_ = false;
};

class DrivePermission {
public:
  RcState update(const RcInput &input, bool interlocksOk)
  {
    if (input.fault != InputFault::None) return reset(RcState::InputFault);
    if (!interlocksOk) return reset(RcState::Interlock);

    if (!input.enable) {
      if (phase_ != Phase::QualifyingOff) {
        phase_ = Phase::QualifyingOff;
        stable_ = {};
      }
      if (input.freshForArm && input.neutral()) {
        stable_.observe(input.enableSampleUs);
      } else {
        stable_ = {};
      }
      return RcState::Disabled;
    }

    if (phase_ == Phase::Armed) return RcState::Armed;
    if (!input.freshForArm || !input.neutral()) return reset(RcState::WaitArm);

    if (phase_ == Phase::QualifyingOff) {
      const bool ready = stable_.ready();
      phase_ = ready ? Phase::QualifyingOn : Phase::NeedsOff;
      stable_ = {};
    }
    if (phase_ == Phase::QualifyingOn) {
      stable_.observe(input.enableSampleUs);
      if (stable_.ready()) {
        phase_ = Phase::Armed;
        return RcState::Armed;
      }
    }
    return RcState::WaitArm;
  }

private:
  enum class Phase : std::uint8_t { NeedsOff, QualifyingOff, QualifyingOn, Armed };

  struct StableSamples {
    std::uint64_t first = 0;
    std::uint64_t latest = 0;
    std::uint8_t count = 0;

    void observe(std::uint64_t time)
    {
      if (count != 0 && time == latest) return;
      if (count == 0) first = time;
      latest = time;
      if (count < ARM_MIN_SAMPLES) ++count;
    }
    bool ready() const { return count >= ARM_MIN_SAMPLES && latest - first >= ARM_STABLE_US; }
  };

  RcState reset(RcState reason)
  {
    phase_ = Phase::NeedsOff;
    stable_ = {};
    return reason;
  }

  Phase phase_ = Phase::NeedsOff;
  StableSamples stable_;
};

}  // namespace rover
