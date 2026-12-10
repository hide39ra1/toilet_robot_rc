#include <cassert>
#include <cmath>
#include <cstdio>
#include "jetson_drive.h"

using namespace rover;

static std::string_view send(JetsonDrive &drive, std::string_view line, std::uint64_t now,
                             bool permitted = true)
{
  drive.beginLoop(permitted, now);
  std::string_view reply;
  for (const auto byte : line) {
    const auto result = drive.receive(byte, permitted, now);
    if (!result.empty()) reply = result;
  }
  return reply;
}

int main()
{
  WheelMix mix{};
  assert(calculateWheelMix(WHEEL_LAYOUT, mix));
  for (const auto &motion : {Motion{1, 0, 0}, Motion{0, -1, 0}, Motion{0, 0, 1},
                             Motion{.334f, -.333f, .333f}}) {
    const auto targets = navigationWheelTargets(mix, motion);
    float peak = 0.0f;
    for (const auto target : targets) peak = std::max(peak, std::abs(target));
    assert(peak == 1.0f);
  }
  const auto lowTargets = navigationWheelTargets(mix, {.5f, 0, 0});
  for (const auto target : lowTargets) assert(std::abs(target) == .5f);
  const auto stoppedTargets = navigationWheelTargets(mix, {});
  for (const auto target : stoppedTargets) assert(target == 0.0f);
  const auto forwardAndTurn = navigationWheelTargets(mix, {.6f, 0, .4f});
  assert(std::abs(forwardAndTurn[0] - 1.0f) < .00001f);
  assert(std::abs(forwardAndTurn[1] - .2f) < .00001f);
  assert(std::abs(forwardAndTurn[2] - 1.0f) < .00001f);
  assert(std::abs(forwardAndTurn[3] - .2f) < .00001f);

  RcInput rc{};
  rc.freshForArm = true;
  const auto allowed = [&] { return autonomousDriveAllowed(rc, RcState::Armed, true); };
  JetsonDrive ch5Test;
  std::uint64_t now = 1000;
  for (const bool selected : {false, true}) {
    rc.rotationHeld = selected;
    assert(allowed());
    assert(send(ch5Test, "NAV ARM\n", now, allowed()) == "\nAUTO ARMED\n");
    send(ch5Test, "NAV DRIVE 500 0 0\n", now + 500, allowed());
    rc.rotationHeld = !selected;
    ch5Test.beginLoop(allowed(), now + 1000);
    assert(ch5Test.armed() && ch5Test.driving() && !ch5Test.stopped());
    rc.horizontal = .2f;
    ch5Test.beginLoop(allowed(), now + 1500);
    assert(!ch5Test.armed() && ch5Test.stopped());
    rc.horizontal = 0.0f;
    now += 2000;
  }
  rc.forward = .2f;
  assert(!allowed());
  rc.forward = 0.0f;
  assert(!autonomousDriveAllowed(rc, RcState::Armed, false));
  assert(!autonomousDriveAllowed(rc, RcState::WaitArm, true));
  rc.freshForArm = false;
  assert(!allowed());
  rc.freshForArm = true;
  rc.fault = InputFault::Stale;
  assert(!allowed());

  JetsonDrive drive;
  assert(send(drive, "NAV ARM\n", 1000, false) == "\nAUTO DENIED\n");
  assert(send(drive, "NAV ARM\n", 2000) == "\nAUTO ARMED\n");
  assert(!drive.driving());
  send(drive, "NAV DRIVE 0 -500 0\n", 3000);
  assert(drive.navigating() && drive.driving() && drive.motion().vy == -0.5f);
  send(drive, "NAV DRIVE 0 0 750\n", 4000);
  assert(drive.driving() && drive.motion().wz == 0.75f);
  send(drive, "NAV DRIVE 0 0 0\n", 5000);
  assert(!drive.driving() && drive.armed());
  send(drive, "NAV DRIVE 300 0 0\n", 6000);
  assert(drive.driving());
  drive.beginLoop(true, 6000 + AUTO_TIMEOUT_US);
  assert(drive.stopped() && !drive.armed());
  send(drive, "NAV DRIVE 1000 0 0\n", 6000 + AUTO_TIMEOUT_US + 1);
  assert(!drive.driving());
  send(drive, "NAV ARM\n", 310000);
  send(drive, "NAV DRIVE -1 0 0\n", 311000);
  assert(drive.stopped() && !drive.armed());
  send(drive, "NAV ARM\n", 312000);
  send(drive, "NAV DRIVE 1000 0 0\n", 313000, false);
  assert(drive.stopped() && !drive.armed());
  send(drive, "NAV DRIVE 1000 0 0\n", 314000);
  assert(!drive.driving() && !drive.armed());
  assert(send(drive, "NAV ARM\n", 314500) == "\nAUTO ARMED\n");
  send(drive, "AUTO STOP\n", 314600);
  send(drive, "AUTO ARM\n", 314700);
  send(drive, "AUTO DRIVE 0 0\n", 315000);
  assert(drive.driving() && !drive.navigating());
  send(drive, "AUTO STOP\n", 316000);
  assert(drive.stopped() && !drive.armed());
  std::puts("Navigation serial commands, stop, manual override, timeout and legacy mode passed.");
}
