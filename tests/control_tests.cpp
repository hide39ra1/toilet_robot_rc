#include <cassert>
#include <cmath>
#include <cstdio>

#include "motor_control.h"

using namespace rover;

namespace {

RcSamples frame(std::uint64_t time, std::uint16_t ch1 = 1500, std::uint16_t ch2 = 1500,
                std::uint16_t ch3 = 1000, std::uint16_t ch4 = 1000,
                std::uint16_t ch5 = 1000, std::uint16_t ch6 = 1000)
{
  return {{{time, ch1, true}, {time, ch2, true}, {time, ch3, true},
           {time, ch4, true}, {time, ch5, true}, {time, ch6, true}}};
}

RcState step(DrivePermission &permission, std::uint64_t time, std::uint16_t ch4,
             std::uint16_t ch1 = 1500, std::uint16_t ch5 = 1000,
             std::uint16_t ch6 = 1000, bool interlocksOk = true)
{
  return permission.update(decodeReceiver(frame(time, ch1, 1500, 1000, ch4, ch5, ch6), time),
                           interlocksOk);
}

void arm(DrivePermission &permission, std::uint64_t start)
{
  for (unsigned frameIndex = 0; frameIndex <= 5; ++frameIndex) {
    assert(step(permission, start + frameIndex * 20000, 1000) == RcState::Disabled);
  }
  for (unsigned frameIndex = 0; frameIndex <= 5; ++frameIndex) {
    const auto state = step(permission, start + 120000 + frameIndex * 20000, 2000);
    assert(state == (frameIndex == 5 ? RcState::Armed : RcState::WaitArm));
  }
}

void testReceiver()
{
  RcSamples missing{};
  auto input = decodeReceiver(missing, 1000);
  assert(input.fault == InputFault::Missing && input.faultChannel == 1);
  auto samples = frame(1000);
  samples[4].seen = false;
  input = decodeReceiver(samples, 1000);
  assert(input.fault == InputFault::Missing && input.faultChannel == 5);
  samples = frame(1000);
  samples[4].timeUs = 0;
  for (auto &sample : samples) {
    if (sample.timeUs != 0) sample.timeUs = RC_TIMEOUT_US;
  }
  input = decodeReceiver(samples, RC_TIMEOUT_US);
  assert(input.fault == InputFault::Stale && input.faultChannel == 5 &&
         input.faultAgeUs == RC_TIMEOUT_US);
  samples = frame(1000);
  samples[5].seen = false;
  assert(decodeReceiver(samples, 1000).fault == InputFault::None);
  assert(decodeReceiver(frame(1000, 1500, 1500, 1000, 1000, 1000, 1500), 1000).neutral());

  input = decodeReceiver(frame(1000, 1500, CH2_FAILSAFE_MIN_US, 1000, 2000), 1000);
  assert(input.fault == InputFault::FailsafeCh2 && input.faultChannel == 2);
  assert(decodeReceiver(frame(1000, 1500, CH2_VALID_MAX_US + 1), 1000).fault == InputFault::Ch2Range);
  assert(decodeReceiver(frame(1000, 1500, CH2_VALID_MIN_US), 1000).fault == InputFault::None);
  assert(decodeReceiver(frame(1000, 1500, CH2_VALID_MAX_US), 1000).fault == InputFault::None);
  input = decodeReceiver(frame(1000, 1500, 1500, 1500), 1000);
  assert(input.fault == InputFault::SwitchRange && input.faultChannel == 3);
  input = decodeReceiver(frame(1000, 1500, 1500, 1000, 1500), 1000);
  assert(input.fault == InputFault::SwitchRange && input.faultChannel == 4);
  input = decodeReceiver(frame(1000, 1500, 1500, 1000, 1000, RC_PULSE_MAX_US + 1), 1000);
  assert(input.fault == InputFault::PulseRange && input.faultChannel == 5);
  assert(readSwitch(1300) == Switch::Off && readSwitch(1700) == Switch::On);
  assert(readSwitch(1301) == Switch::Invalid && readSwitch(1699) == Switch::Invalid);

  const auto released = decodeReceiver(frame(1000, 1500, 1500, 1000, 2000, 1000, 2000), 1000);
  const auto held = decodeReceiver(frame(1000, 1500, 1500, 2000, 2000, 2000, 1000), 1000);
  assert(released.enable && !released.rotationHeld && released.neutral() && !released.speedHigh);
  assert(held.enable && held.rotationHeld && !held.neutral() && held.speedHigh);
  assert(decodeReceiver(frame(1000, 2000, 1900), 1000).forward == 1.0f);
  assert(decodeReceiver(frame(1000, 2000, 1900), 1000).horizontal == 1.0f);
}

void testHorizontalControl()
{
  HorizontalControl control;
  const auto move = [&](std::uint16_t ch1, std::uint16_t ch5, std::uint16_t ch2 = 1500) {
    return control.update(decodeReceiver(frame(1000, ch1, ch2, 1000, 2000, ch5, 2000), 1000));
  };

  const auto slideRight = move(2000, 1000, 1900);
  assert(slideRight.vx == 1.0f && slideRight.vy == 1.0f && slideRight.wz == 0.0f);
  const auto slideLeft = move(1000, 1000, 1100);
  assert(slideLeft.vx == -1.0f && slideLeft.vy == -1.0f && slideLeft.wz == 0.0f);
  const auto turnLeft = move(1000, 2000);
  assert(turnLeft.vx == 0.0f && turnLeft.vy == 0.0f && turnLeft.wz == -1.0f);
  const auto turnRight = move(2000, 2000);
  assert(turnRight.vy == 0.0f && turnRight.wz == 1.0f);

  const auto released = move(2000, 1000, 1900);
  assert(released.vx == 1.0f && released.vy == 0.0f && released.wz == 0.0f);
  assert(control.waitingForCenter());
  assert(move(1000, 1000).vy == 0.0f);
  assert(move(1000, 2000).wz == 0.0f);
  move(1500, 1000);
  assert(!control.waitingForCenter());
  assert(move(2000, 1000).vy == 1.0f);

  move(2000, 2000);
  move(2000, 1000);
  const auto lost = move(2000, 1500);
  assert(lost.vx == 0.0f && lost.vy == 0.0f && lost.wz == 0.0f);
  assert(!control.waitingForCenter());
}

void testPermission()
{
  DrivePermission permission;
  assert(step(permission, 0, 2000) == RcState::WaitArm);

  // 同じOFFパルスを繰り返し評価しても、安定した複数サンプルにならない。
  const auto singleOff = frame(1000);
  assert(permission.update(decodeReceiver(singleOff, 1000), true) == RcState::Disabled);
  assert(permission.update(decodeReceiver(singleOff, 40000), true) == RcState::Disabled);
  assert(step(permission, 50000, 2000) == RcState::WaitArm);
  assert(step(permission, 180000, 2000) == RcState::WaitArm);

  for (unsigned n = 0; n <= 5; ++n) assert(step(permission, 200000 + n * 20000, 1000) == RcState::Disabled);
  assert(step(permission, 320000, 2000, 1750) == RcState::WaitArm);
  assert(step(permission, 500000, 2000) == RcState::WaitArm);
  for (unsigned n = 0; n <= 5; ++n) assert(step(permission, 600000 + n * 20000, 1000) == RcState::Disabled);
  assert(step(permission, 720000, 2000, 1500, 2000, 2000) == RcState::WaitArm);
  assert(step(permission, 900000, 2000) == RcState::WaitArm);

  arm(permission, 1000000);
  assert(step(permission, 1220500, 2000, 1500, 1000, 2000) == RcState::Armed);
  assert(step(permission, 1221000, 2000, 1500, 1000, 1000, false) == RcState::Interlock);
  assert(step(permission, 1300000, 2000) == RcState::WaitArm);
  arm(permission, 1400000);

  const auto lost = decodeReceiver(frame(1630000, 1500, CH2_FAILSAFE_MIN_US, 1000, 2000), 1630000);
  assert(permission.update(lost, true) == RcState::InputFault);
  assert(step(permission, 1700000, 2000) == RcState::WaitArm);
  arm(permission, 1800000);
  const auto stale = decodeReceiver(frame(2020000, 1500, 1500, 1000, 2000), 2020000 + RC_TIMEOUT_US);
  assert(permission.update(stale, true) == RcState::InputFault);
  assert(step(permission, 2200000, 2000) == RcState::WaitArm);
  arm(permission, 2300000);
  assert(step(permission, 2521000, 1000) == RcState::Disabled);
}

void testWheelConsole()
{
  WheelConsoleInput parser;
  assert(parser.push('x') == ConsoleCommand::None);
  assert(parser.push('1') == ConsoleCommand::None);
  assert(parser.push('\r') == ConsoleCommand::None);
  assert(parser.push('\n') == ConsoleCommand::None);
  parser.push('1');
  parser.push('2');
  assert(parser.push('\n') == ConsoleCommand::None);
  parser.push('2');
  parser.reset();
  assert(parser.push('\r') == ConsoleCommand::None);
  parser.push('2');
  assert(parser.push('\r') == ConsoleCommand::FrontRight);
  assert(parser.push('\n') == ConsoleCommand::None);
  parser.push('0');
  assert(parser.push('\n') == ConsoleCommand::Stop);
}

void testWheelOutput()
{
  constexpr std::array<WheelLayout, MOTOR_COUNT> unconfigured{};
  constexpr std::array<WheelLayout, MOTOR_COUNT> parallel = {{
    {100, -100, 0}, {100, 100, 0}, {-100, -100, 0}, {-100, 100, 0}
  }};
  WheelMix mix{};
  assert(!calculateWheelMix(unconfigured, mix));
  assert(!calculateWheelMix(parallel, mix));
  assert(calculateWheelMix(WHEEL_LAYOUT, mix));

  constexpr WheelValues moveRightSigns{{1, -1, -1, 1}};
  constexpr WheelValues turnRightSigns{{1, -1, 1, -1}};
  for (const auto &speed : {LOW_SPEED, NORMAL_SPEED}) {
    const auto forward = wheelTargets(mix, {1, 0, 0}, speed);
    const auto moveRight = wheelTargets(mix, {0, 1, 0}, speed);
    const auto left = wheelTargets(mix, {0, 0, -1}, speed);
    const auto right = wheelTargets(mix, {0, 0, 1}, speed);
    const auto combined = wheelTargets(mix, {1, 1, 1}, speed);
    for (std::size_t wheel = 0; wheel < MOTOR_COUNT; ++wheel) {
      assert(forward[wheel] > 0.0f);
      assert(moveRight[wheel] * moveRightSigns[wheel] > 0.0f);
      assert(right[wheel] * turnRightSigns[wheel] > 0.0f);
      assert(std::abs(left[wheel] + right[wheel]) < 1e-6f);
      assert(std::abs(combined[wheel]) <= speedLimit(speed) + 1e-6f);
    }
  }
  const auto driveForward = wheelTargets(mix, {1, 0, 0}, NORMAL_SPEED);
  const auto driveSideways = wheelTargets(mix, {0, 1, 0}, NORMAL_SPEED);
  const auto driveRotation = wheelTargets(mix, {0, 0, 1}, NORMAL_SPEED);
  for (std::size_t wheel = 0; wheel < MOTOR_COUNT; ++wheel) {
    assert(std::abs(std::abs(driveForward[wheel]) - NORMAL_SPEED.forward / std::sqrt(2.0f)) < 1e-6f);
    assert(std::abs(std::abs(driveSideways[wheel]) - NORMAL_SPEED.sideways / std::sqrt(2.0f)) < 1e-6f);
    assert(std::abs(std::abs(driveRotation[wheel]) - NORMAL_SPEED.rotation) < 1e-6f);
  }

  WheelRamp ramp;
  assert(ramp.update(0.18f, 0.18f, 0.10f, 1000) == 0.18f);
  assert(ramp.update(-0.18f, 0.18f, 0.02f, 21000) > 0.0f);
  assert(ramp.update(-0.18f, 0.18f, 0.10f, 121000) == 0.0f);
  assert(ramp.update(-0.18f, 0.18f, 0.02f, 121000 + REVERSAL_ZERO_US - 1) == 0.0f);
  assert(ramp.update(-0.18f, 0.18f, 0.02f, 121000 + REVERSAL_ZERO_US) < 0.0f);
  ramp.stop(300000);
  assert(ramp.update(0.18f, 0.18f, 0.10f, 300001) == 0.0f);
  assert(ramp.update(0.10f, 0.10f, 0.10f, 300000 + REVERSAL_ZERO_US) == 0.10f);
  assert(ramp.update(0.18f, 0.18f, 0.10f, 500000) == 0.18f);
  assert(ramp.update(0.10f, 0.10f, 0.001f, 501000) <= 0.10f);
}

void testManualDrive()
{
  HorizontalControl horizontalControl;
  ManualDrive trial;
  const auto apply = [&](std::uint64_t time, std::uint16_t ch2, std::uint16_t ch4 = 996,
                         bool interlocksOk = true, std::uint16_t ch1 = 1500,
                         std::uint16_t ch5 = 1000) {
    auto samples = frame(time, ch1, ch2, 996, ch4, ch5);
    if (ch4 == 0) samples[3].seen = false;
    const auto input = decodeReceiver(samples, time, false);
    return trial.update(input, horizontalControl.update(input), interlocksOk, time);
  };

  assert(apply(0, 1700) == RcState::WaitArm && !trial.driving());
  assert(apply(10000, 1529) == RcState::WaitArm && !trial.driving());
  assert(apply(10000 + ARM_STABLE_US - 1, 1529, 1500) == RcState::WaitArm && !trial.driving());
  assert(apply(10000 + ARM_STABLE_US, 1529, 0) == RcState::Armed && !trial.driving());

  constexpr std::uint64_t startUs = 120000;
  assert(apply(startUs, 1700, 996) == RcState::Armed && trial.driving());
  assert(apply(startUs + 10000, 1700, 1994) == RcState::Armed && trial.driving());
  assert(apply(startUs + 20000, 1700, 1500) == RcState::Armed && trial.driving());
  assert(apply(startUs + 300000, 1700, 0) == RcState::Armed && trial.driving());
  assert(apply(600000, 1700) == RcState::Armed && trial.driving());
  assert(apply(605000, 1529) == RcState::Armed && !trial.driving());

  assert(apply(610000, 1300) == RcState::Armed && trial.driving());
  assert(apply(615000, 1529) == RcState::Armed && !trial.driving());
  assert(apply(620000, 1700) == RcState::Armed && trial.driving());
  assert(apply(625000, 1529) == RcState::Armed && !trial.driving());

  assert(apply(800000, 1529, 996, true, 1500, 2000) == RcState::Armed && !trial.driving());
  assert(apply(920000, 1529, 996, true, 1750, 2000) == RcState::Armed && trial.driving());
  assert(apply(940000, 1529, 996, true, 1750, 1000) == RcState::WaitArm && !trial.driving());
  assert(apply(1060000, 1529, 996, true, 1750, 1000) == RcState::WaitArm && !trial.driving());

  assert(apply(1100000, 1529) == RcState::WaitArm && !trial.driving());
  assert(apply(1100000 + ARM_STABLE_US, 1529) == RcState::Armed && !trial.driving());
  assert(apply(1220000, 1300) == RcState::Armed && trial.driving());
  assert(apply(1240000, CH2_FAILSAFE_MIN_US) == RcState::InputFault && !trial.driving());
  assert(apply(1260000, 1300) == RcState::WaitArm && !trial.driving());

  assert(apply(1300000, 1529) == RcState::WaitArm && !trial.driving());
  assert(apply(1300000 + ARM_STABLE_US, 1529) == RcState::Armed && !trial.driving());
  assert(apply(1420000, 1300) == RcState::Armed && trial.driving());
  assert(apply(1440000, 1300, 996, false) == RcState::Interlock && !trial.driving());
  assert(apply(1460000, 1300) == RcState::WaitArm && !trial.driving());

  constexpr std::uint64_t centeredUs = 1500000;
  assert(apply(centeredUs, 1529) == RcState::WaitArm && !trial.driving());
  assert(apply(centeredUs + ARM_STABLE_US, 1529) == RcState::Armed && !trial.driving());
  assert(apply(1620000, 1700) == RcState::Armed && trial.driving());
  assert(apply(6620000, 1700) == RcState::Armed && trial.driving());
  assert(apply(6640000, 1529) == RcState::Armed && !trial.driving());
}

void testManualDriveSpeed()
{
  ManualDrive trial;
  HorizontalControl horizontalControl;
  const auto update = [&](std::uint64_t time, std::uint16_t ch3, std::uint16_t ch2 = 1500) {
    const auto input = decodeReceiver(frame(time, 1500, ch2, ch3), time, false);
    trial.update(input, horizontalControl.update(input), true, time);
    return trial.highSpeedSelected(input);
  };

  assert(!update(0, 1994));
  assert(!update(ARM_STABLE_US, 1994));
  assert(!update(ARM_STABLE_US + 1000, 1500));
  assert(!update(ARM_STABLE_US + 2000, 1994));
  assert(!update(ARM_STABLE_US + 3000, 996));
  constexpr auto startUs = 2 * ARM_STABLE_US + 10000;
  assert(update(startUs - 1000, 1994));
  assert(update(startUs, 1700, 1700) && trial.driving());
  assert(update(startUs + 300000, 1994, 1700) && trial.driving());
  assert(update(startUs + 5000000, 1994, 1700) && trial.driving());
  assert(!update(startUs + 5010000, 996, 1700) && trial.driving());
  assert(!update(startUs + 5020000, 996) && !trial.driving());
}

}  // namespace

int main()
{
  testReceiver();
  testHorizontalControl();
  testPermission();
  testWheelConsole();
  testWheelOutput();
  testManualDrive();
  testManualDriveSpeed();
  std::puts("RC decoding, arming, stops, console commands and wheel output tests passed.");
}
