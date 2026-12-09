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
  send(drive, "AUTO ARM\n", 314000);
  send(drive, "AUTO DRIVE 0 0\n", 315000);
  assert(drive.driving() && !drive.navigating());
  send(drive, "AUTO STOP\n", 316000);
  assert(drive.stopped() && !drive.armed());
  std::puts("Navigation serial commands, stop, manual override, timeout and legacy mode passed.");
}
