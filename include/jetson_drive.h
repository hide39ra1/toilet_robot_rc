#pragma once

#include <charconv>
#include <string_view>

#include "motor_control.h"

namespace rover {

constexpr float AUTO_PWM = 0.80f;
constexpr float AUTO_RAMP_PER_SEC = AUTO_PWM / 0.10f;
constexpr std::uint64_t AUTO_TIMEOUT_US = 300000;

inline WheelValues autoWheelTargets(const WheelMix &mix, const Motion &motion)
{
  auto targets = wheelTargets(mix, motion, {1.0f, 1.0f, 1.0f});
  float peak = 0.0f;
  for (const float target : targets) peak = std::max(peak, std::abs(target));
  if (peak > 0.0f) {
    for (auto &target : targets) target *= AUTO_PWM / peak;
  }
  return targets;
}

class JetsonDrive {
public:
  void beginLoop(bool permitted, std::uint64_t nowUs)
  {
    stopped_ = false;
    if (armed_ && (!permitted || nowUs - lastCommandUs_ >= AUTO_TIMEOUT_US)) stop();
  }

  std::string_view receive(char byte, bool permitted, std::uint64_t nowUs)
  {
    if (byte != '\n') {
      if (length_ < line_.size()) {
        line_[length_++] = byte;
      } else {
        length_ = line_.size() + 1;
        if (armed_) stop();
      }
      return {};
    }
    std::string_view line(line_.data(), length_ <= line_.size() ? length_ : 0);
    length_ = 0;
    if (!line.empty() && line.back() == '\r') line.remove_suffix(1);

    if (line == "PING") return "\nPONG\n";
    if (line == "AUTO STOP") {
      if (armed_) stop();
      return {};
    }
    if (line == "AUTO ARM") {
      if (!permitted || stopped_ || armed_) return "\nAUTO DENIED\n";
      lastCommandUs_ = nowUs;
      armed_ = true;
      return "\nAUTO ARMED\n";
    }
    if (!armed_) return {};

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

  bool driving() const { return armed_ && motion_.vx > 0.0f; }
  bool stopped() const { return stopped_; }
  const Motion &motion() const { return motion_; }

private:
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
    armed_ = false;
  }

  std::array<char, 32> line_{};
  std::size_t length_ = 0;
  std::uint64_t lastCommandUs_ = 0;
  Motion motion_{};
  bool armed_ = false;
  bool stopped_ = false;
};

}  // namespace rover

