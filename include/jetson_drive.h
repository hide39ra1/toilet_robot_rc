#pragma once

#include <charconv>
#include <string_view>

#include "motor_control.h"

namespace rover {

constexpr float AUTO_PWM = 0.80f;
constexpr float AUTO_RAMP_PER_SEC = AUTO_PWM / 0.10f;
constexpr float NAV_PWM = 1.00f;
constexpr float NAV_RAMP_PER_SEC = NAV_PWM / 0.10f;
constexpr std::uint64_t AUTO_TIMEOUT_US = 300000;

inline bool autonomousDriveAllowed(const RcInput &input, RcState state, bool gateReady)
{
  return state == RcState::Armed && gateReady && input.fault == InputFault::None &&
         input.freshForArm && input.sticksCentered();
}

inline void setPeakWheelOutput(WheelValues &targets, float limit)
{
  float peak = 0.0f;
  for (const float target : targets) peak = std::max(peak, std::abs(target));
  if (peak > 0.0f) {
    for (auto &target : targets) target = target / peak * limit;
  }
}

inline WheelValues autoWheelTargets(const WheelMix &mix, const Motion &motion)
{
  auto targets = wheelTargets(mix, motion, {1.0f, 1.0f, 1.0f});
  setPeakWheelOutput(targets, AUTO_PWM);
  return targets;
}

inline WheelValues navigationWheelTargets(const WheelMix &mix, const Motion &motion)
{
  auto targets = wheelTargets(mix, motion, {NAV_PWM, NAV_PWM, NAV_PWM}, true);
  // The serial command uses steps of 0.001. Normalize at full scale despite float rounding.
  if (std::abs(motion.vx) + std::abs(motion.vy) + std::abs(motion.wz) >= 0.9999f) {
    setPeakWheelOutput(targets, NAV_PWM);
  }
  return targets;
}

class JetsonDrive {
public:
  void beginLoop(bool permitted, std::uint64_t nowUs)
  {
    stopped_ = false;
    if (armed() && (!permitted || nowUs - lastCommandUs_ >= AUTO_TIMEOUT_US)) stop();
  }

  std::string_view receive(char byte, bool permitted, std::uint64_t nowUs)
  {
    if (byte != '\n') {
      if (length_ < line_.size()) {
        line_[length_++] = byte;
      } else {
        length_ = line_.size() + 1;
        if (armed()) stop();
      }
      return {};
    }
    std::string_view line(line_.data(), length_ <= line_.size() ? length_ : 0);
    length_ = 0;
    if (!line.empty() && line.back() == '\r') line.remove_suffix(1);

    if (line == "PING") return "\nPONG\n";
    if (line == "AUTO STOP") {
      if (armed()) stop();
      return {};
    }
    if (line == "AUTO ARM" || line == "NAV ARM") {
      if (!permitted || stopped_ || armed()) return "\nAUTO DENIED\n";
      lastCommandUs_ = nowUs;
      mode_ = line == "NAV ARM" ? Mode::Navigation : Mode::WallFollowing;
      return "\nAUTO ARMED\n";
    }
    if (!armed()) return {};

    if (navigating()) {
      if (readNavigation(line)) lastCommandUs_ = nowUs;
      else stop();
      return {};
    }

    constexpr std::string_view prefix = "AUTO DRIVE ";
    if (line.substr(0, prefix.size()) == prefix) {
      line.remove_prefix(prefix.size());
      const auto space = line.find(' ');
      int lateral = 0;
      int turn = 0;
      if (space != std::string_view::npos &&
          parseAxis(line.substr(0, space), 150, lateral) &&
          parseAxis(line.substr(space + 1), 200, turn)) {
        motion_ = {1.0f, lateral / 1000.0f, turn / 1000.0f};
        lastCommandUs_ = nowUs;
        return {};
      }
    }
    stop();
    return {};
  }

  bool armed() const { return mode_ != Mode::None; }
  bool navigating() const { return mode_ == Mode::Navigation; }
  bool driving() const
  {
    return armed() && (motion_.vx != 0.0f || motion_.vy != 0.0f || motion_.wz != 0.0f);
  }
  bool stopped() const { return stopped_; }
  const Motion &motion() const { return motion_; }

private:
  enum class Mode { None, WallFollowing, Navigation };

  bool readNavigation(std::string_view line)
  {
    constexpr std::string_view prefix = "NAV DRIVE ";
    if (line.substr(0, prefix.size()) != prefix) return false;
    line.remove_prefix(prefix.size());
    const auto first = line.find(' ');
    if (first == std::string_view::npos) return false;
    const auto second = line.find(' ', first + 1);
    if (second == std::string_view::npos) return false;
    int forward = 0;
    int lateral = 0;
    int turn = 0;
    if (!parseAxis(line.substr(0, first), 1000, forward) || forward < 0 ||
        !parseAxis(line.substr(first + 1, second - first - 1), 1000, lateral) ||
        !parseAxis(line.substr(second + 1), 1000, turn)) {
      return false;
    }
    motion_ = {forward / 1000.0f, lateral / 1000.0f, turn / 1000.0f};
    return true;
  }

  static bool parseAxis(std::string_view text, int limit, int &value)
  {
    if (text.empty()) return false;
    const auto *end = text.data() + text.size();
    const auto result = std::from_chars(text.data(), end, value);
    return result.ec == std::errc{} && result.ptr == end && value >= -limit && value <= limit;
  }

  void stop()
  {
    motion_ = {};
    stopped_ = true;
    mode_ = Mode::None;
  }

  std::array<char, 32> line_{};
  std::size_t length_ = 0;
  std::uint64_t lastCommandUs_ = 0;
  Motion motion_{};
  Mode mode_ = Mode::None;
  bool stopped_ = false;
};

}  // namespace rover

