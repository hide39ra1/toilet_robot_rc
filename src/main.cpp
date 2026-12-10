#include <Arduino.h>
#include <cstdio>
#include <esp_task_wdt.h>
#include <optional>

#include "jetson_drive.h"

namespace {

using namespace rover;

constexpr bool monitorMode = RUN_MODE == 1;
constexpr bool wheelTestMode = RUN_MODE == 2;
constexpr bool driveMode = RUN_MODE == 0;

struct RcChannel {
  RcSample sample;
  std::uint64_t riseUs = 0;
  std::uint8_t pin = 0;
  bool waitingForFall = false;
};

std::array<RcChannel, RC_COUNT> rcChannels;
portMUX_TYPE inputMux = portMUX_INITIALIZER_UNLOCKED;
bool estopInterrupted = false;

void IRAM_ATTR captureRcEdge(void *argument)
{
  auto &channel = *static_cast<RcChannel *>(argument);
  const bool high = gpio_get_level(static_cast<gpio_num_t>(channel.pin));
  const std::uint64_t now = esp_timer_get_time();

  portENTER_CRITICAL_ISR(&inputMux);
  if (high) {
    channel.riseUs = now;
    channel.waitingForFall = true;
  } else if (channel.waitingForFall) {
    const auto width = now - channel.riseUs;
    channel.waitingForFall = false;
    channel.sample = {now, width <= UINT16_MAX ? static_cast<std::uint16_t>(width) : std::uint16_t{0}, true};
  }
  portEXIT_CRITICAL_ISR(&inputMux);
}

void IRAM_ATTR captureEstop()
{
  portENTER_CRITICAL_ISR(&inputMux);
  estopInterrupted = true;
  portEXIT_CRITICAL_ISR(&inputMux);
}

struct InputSnapshot {
  RcSamples samples;
  std::uint64_t nowUs;
  bool estopClosed;
  bool estopOpened;
};

InputSnapshot readInputs()
{
  InputSnapshot result{};
  portENTER_CRITICAL(&inputMux);
  for (std::size_t index = 0; index < rcChannels.size(); ++index) {
    result.samples[index] = rcChannels[index].sample;
  }
  result.estopOpened = estopInterrupted;
  estopInterrupted = false;
  portEXIT_CRITICAL(&inputMux);
  result.estopClosed = digitalRead(ESTOP_GPIO) == LOW;
  result.nowUs = esp_timer_get_time();
  return result;
}

struct MotorOutput {
  bool attached = false;
  bool forward = false;
  std::uint32_t duty = 0;
};

std::array<MotorOutput, MOTOR_COUNT> motorOutputs{};
std::array<WheelRamp, MOTOR_COUNT> ramps{};
WheelMix wheelMix{};
bool haveWheelMix = false;
bool pwmFault = false;
bool watchdogOk = false;

void pinLow(std::uint8_t pin)
{
  gpio_set_level(static_cast<gpio_num_t>(pin), LOW);
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
}

void latchPwmFault()
{
  pwmFault = true;
  for (std::size_t index = 0; index < motorOutputs.size(); ++index) {
    const auto pin = MOTOR_PINS[index].pwm;
    if (motorOutputs[index].attached) {
      ledcWrite(pin, 0);
      ledcDetach(pin);
    }
    pinLow(pin);
    motorOutputs[index] = {};
  }
}

void setupMotorPins()
{
  for (const auto &motor : MOTOR_PINS) {
    pinLow(motor.pwm);
    pinLow(motor.dir);
  }
  if constexpr (monitorMode) return;

  for (std::size_t index = 0; index < motorOutputs.size(); ++index) {
    const auto pin = MOTOR_PINS[index].pwm;
    motorOutputs[index].attached = ledcAttach(pin, MOTOR_PWM_FREQ, MOTOR_PWM_BITS);
    if (!motorOutputs[index].attached || !ledcWrite(pin, 0)) {
      latchPwmFault();
      return;
    }
  }
}

bool writeMotor(std::size_t index, float command)
{
  auto &output = motorOutputs[index];
  if (pwmFault || !output.attached) return false;

  const auto &pins = MOTOR_PINS[index];
  const float value = pins.reversed ? -command : command;
  const bool forward = value >= 0.0f;
  const auto duty = static_cast<std::uint32_t>(std::abs(value) * PWM_FULL);

  if (duty != 0 && forward != output.forward) {
    // 方向変更前に、少なくともPWMの1周期分は0を出す。
    if (output.duty != 0 && !ledcWrite(pins.pwm, 0)) {
      latchPwmFault();
      return false;
    }
    output.duty = 0;
    delayMicroseconds((1000000UL + MOTOR_PWM_FREQ - 1) / MOTOR_PWM_FREQ);
    digitalWrite(pins.dir, forward ? HIGH : LOW);
    output.forward = forward;
  }
  if (duty != output.duty && !ledcWrite(pins.pwm, duty)) {
    latchPwmFault();
    return false;
  }
  output.duty = duty;
  return true;
}

void stopAll(std::uint64_t nowUs)
{
  for (std::size_t index = 0; index < motorOutputs.size(); ++index) {
    ramps[index].stop(nowUs);
    if (motorOutputs[index].duty != 0) writeMotor(index, 0.0f);
  }
}

bool anyMotorOutput()
{
  for (const auto &output : motorOutputs) {
    if (output.duty != 0) return true;
  }
  return false;
}

void applyWheelTargets(const WheelValues &targets, float cap, float dt, std::uint64_t nowUs,
                       std::optional<float> rampPerSec)
{
  for (std::size_t index = 0; index < motorOutputs.size(); ++index) {
    if (!writeMotor(index, ramps[index].update(targets[index], cap, dt, nowUs, rampPerSec))) return;
  }
}

void moveRover(const Motion &motion, bool speedHigh, float dt, std::uint64_t nowUs)
{
  const auto speed = manualSpeedForMotion(NORMAL_SPEED, motion, speedHigh);
  applyWheelTargets(wheelTargets(wheelMix, motion, speed, true), speedLimit(speed),
                    dt, nowUs, std::nullopt);
}

bool serviceJetson(JetsonDrive &drive, bool permitted, std::uint64_t nowUs)
{
  static std::string_view reply;
  static bool partialReply = false;
  drive.beginLoop(permitted, nowUs);
  auto flushReply = [&] {
    if (!reply.empty() && Serial.availableForWrite() >= static_cast<int>(reply.size())) {
      const auto sent = Serial.write(reinterpret_cast<const std::uint8_t *>(reply.data()), reply.size());
      reply.remove_prefix(sent);
      partialReply = !reply.empty() && (partialReply || sent != 0);
    }
  };
  flushReply();
  for (int count = 0; count < 64 && Serial.available() > 0; ++count) {
    const int byte = Serial.read();
    if (byte < 0) break;
    const auto response = drive.receive(static_cast<char>(byte), permitted, nowUs);
    if (reply.empty()) reply = response;
  }
  if (drive.stopped() && reply.empty()) reply = "\nAUTO STOPPED\n";
  flushReply();
  return partialReply;
}

void wheelTest(bool allowed, std::uint64_t nowUs)
{
  static WheelConsoleInput parser;
  static bool awaitingEmpty = true;
  static int activeWheel = -1;
  static std::uint64_t startUs = 0;

  if (!allowed || awaitingEmpty) {
    activeWheel = -1;
    parser.reset();
    for (int count = 0; count < 64 && Serial.available(); ++count) Serial.read();
    awaitingEmpty = !allowed || Serial.available() != 0;
    return;
  }

  ConsoleCommand requestedWheel = ConsoleCommand::None;
  bool stopRequested = false;
  for (int count = 0; count < 64 && Serial.available(); ++count) {
    const auto request = parser.push(static_cast<char>(Serial.read()));
    if (request == ConsoleCommand::Stop) stopRequested = true;
    else if (request != ConsoleCommand::None && requestedWheel == ConsoleCommand::None) {
      requestedWheel = request;
    }
  }
  if (stopRequested) {
    activeWheel = -1;
    stopAll(nowUs);
    parser.reset();
    awaitingEmpty = true;
    Serial.println("WHEEL_TEST: STOP");
    return;
  }

  if (activeWheel >= 0 && nowUs - startUs >= 1000ULL * TEST_DURATION_MS) {
    activeWheel = -1;
    stopAll(nowUs);
    Serial.println("WHEEL_TEST: DONE");
    return;
  }
  if (activeWheel < 0 && requestedWheel != ConsoleCommand::None && !Serial.available()) {
    activeWheel = static_cast<int>(requestedWheel) - 1;
    startUs = nowUs;
  }
  if (activeWheel >= 0) writeMotor(static_cast<std::size_t>(activeWheel), WHEEL_TEST_PWM);
}

const char *inputFaultName(InputFault fault)
{
  switch (fault) {
    case InputFault::None: return "NONE";
    case InputFault::Missing: return "MISSING";
    case InputFault::Stale: return "STALE";
    case InputFault::PulseRange: return "PULSE_RANGE";
    case InputFault::FailsafeCh2: return "FAILSAFE_CH2";
    case InputFault::Ch2Range: return "CH2_RANGE";
    case InputFault::SwitchRange: return "SWITCH_RANGE";
  }
  return "UNKNOWN";
}

const char *stateName(RcState state)
{
  switch (state) {
    case RcState::InputFault: return "INPUT_FAULT";
    case RcState::Interlock: return "INTERLOCK";
    case RcState::Disabled: return "DISABLED";
    case RcState::WaitArm: return "WAIT_ARM";
    case RcState::Armed: return "ARMED";
  }
  return "UNKNOWN";
}

enum class OutputGate : std::uint8_t {
  Ready, MonitorOnly, PwmFault, Watchdog, LoopGap, LayoutUnverified
};

OutputGate checkOutputGate(const InputSnapshot &sample, bool loopOk)
{
  if (pwmFault) return OutputGate::PwmFault;
  if (!watchdogOk) return OutputGate::Watchdog;
  if (!loopOk) return OutputGate::LoopGap;
  if constexpr (monitorMode) return OutputGate::MonitorOnly;
  if (!wheelTestMode && !haveWheelMix) return OutputGate::LayoutUnverified;
  return OutputGate::Ready;
}

const char *gateName(OutputGate gate)
{
  switch (gate) {
    case OutputGate::Ready: return "READY";
    case OutputGate::MonitorOnly: return "MONITOR_ONLY";
    case OutputGate::PwmFault: return "PWM_FAULT";
    case OutputGate::Watchdog: return "WATCHDOG_FAULT";
    case OutputGate::LoopGap: return "LOOP_GAP";
    case OutputGate::LayoutUnverified: return "WHEEL_LAYOUT_UNVERIFIED";
  }
  return "UNKNOWN";
}

void logStatus(const InputSnapshot &sample, const RcInput &input, const Motion &motion,
               bool waitingForCenter, bool speedHigh, RcState state, OutputGate gate,
               std::uint64_t peakLoopUs)
{
  char line[384];
  const auto &raw = sample.samples;
  const char *horizontal = waitingForCenter ? "CENTER_REQUIRED"
                           : input.rotationHeld ? "ROTATION" : "LATERAL";
  const char *enableSwitch = driveMode ? "IGNORED" : (input.enable ? "ON" : "OFF");
  const char *speedName = speedHigh ? "HIGH" : "LOW";
  const auto speed = manualSpeedForMotion(NORMAL_SPEED, motion, speedHigh);
  const float cap = wheelTestMode ? WHEEL_TEST_PWM : speedLimit(speed);
  const int count = std::snprintf(line, sizeof(line),
    "RC: %u %u %u %u %u %u | vx=%+.2f vy=%+.2f wz=%+.2f | SPEED=%s PWM_LIMIT=%.2f"
    " | STATE=%s GATE=%s MOTOR_PWM=%s (%u/%u/%u/%u) | CH4=%s CH5=%s HORIZONTAL=%s"
    " | INPUT=%s CH=%u US=%u AGE_US=%llu | ESTOP=%s PEAK_LOOP_US=%llu\n",
    static_cast<unsigned>(raw[0].pulseUs), static_cast<unsigned>(raw[1].pulseUs),
    static_cast<unsigned>(raw[2].pulseUs), static_cast<unsigned>(raw[3].pulseUs),
    static_cast<unsigned>(raw[4].pulseUs), static_cast<unsigned>(raw[5].pulseUs),
    motion.vx, motion.vy, motion.wz, speedName, cap,
    stateName(state), gateName(gate), anyMotorOutput() ? "ON" : "ZERO",
    static_cast<unsigned>(motorOutputs[0].duty), static_cast<unsigned>(motorOutputs[1].duty),
    static_cast<unsigned>(motorOutputs[2].duty), static_cast<unsigned>(motorOutputs[3].duty),
    enableSwitch, input.rotationHeld ? "ON" : "OFF", horizontal,
    inputFaultName(input.fault), static_cast<unsigned>(input.faultChannel),
    static_cast<unsigned>(input.faultPulse), static_cast<unsigned long long>(input.faultAgeUs),
    sample.estopClosed ? "CLOSED" : "OPEN", static_cast<unsigned long long>(peakLoopUs));
  if (count > 0) {
    const auto length = std::min(static_cast<std::size_t>(count), sizeof(line) - 1);
    // 送信バッファに空きがなければ出力を捨て、制御ループを止めない。
    if (static_cast<std::size_t>(Serial.availableForWrite()) < length) return;
    Serial.write(reinterpret_cast<const std::uint8_t *>(line), length);
  }
}

}  // namespace

void setup()
{
  setupMotorPins();
  pinMode(ESTOP_GPIO, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ESTOP_GPIO), captureEstop, RISING);
#if !ARDUINO_USB_CDC_ON_BOOT
  // UARTのFIFOより長いRCログを、制御ループを待たせずに送信する。
  Serial.setTxBufferSize(1024);
#endif
  Serial.begin(115200);

  if constexpr (RUN_MODE == 0) {
    haveWheelMix = calculateWheelMix(WHEEL_LAYOUT, wheelMix);
  }

  for (std::size_t index = 0; index < rcChannels.size(); ++index) {
    auto &channel = rcChannels[index];
    channel.pin = RC_PINS[index];
    pinMode(channel.pin, INPUT_PULLDOWN);
    attachInterruptArg(digitalPinToInterrupt(channel.pin), captureRcEdge, &channel, CHANGE);
  }

  watchdogOk = monitorMode || esp_task_wdt_status(nullptr) == ESP_OK || esp_task_wdt_add(nullptr) == ESP_OK;
}

void loop()
{
  static HorizontalControl horizontalControl;
  static std::uint64_t previousLoopUs = esp_timer_get_time();
  static std::uint64_t peakLoopUs = 0;
  static std::uint32_t previousLogMs = 0;
  static RcState previousState = RcState::Armed;
  static OutputGate previousGate = OutputGate::Ready;

  const auto sample = readInputs();
  const auto intervalUs = sample.nowUs - previousLoopUs;
  previousLoopUs = sample.nowUs;
  peakLoopUs = std::max(peakLoopUs, intervalUs);
  const bool loopOk = intervalUs < LOOP_GAP_US;

  const auto input = decodeReceiver(sample.samples, sample.nowUs, !driveMode);
  const auto motion = horizontalControl.update(input);
  const auto gate = checkOutputGate(sample, loopOk);
  RcState state;
  bool motionAllowed;
  bool speedHigh = input.speedHigh;
  if constexpr (driveMode) {
    static ManualDrive manualDrive;
    state = manualDrive.update(input, motion, gate == OutputGate::Ready, sample.nowUs);
    motionAllowed = manualDrive.driving();
    speedHigh = manualDrive.highSpeedSelected(input);
  } else {
    static DrivePermission permission;
    state = permission.update(input, gate == OutputGate::Ready || gate == OutputGate::MonitorOnly);
    motionAllowed = state == RcState::Armed && gate == OutputGate::Ready;
  }

  bool replyInProgress = false;
  if constexpr (wheelTestMode) {
    if (!motionAllowed) stopAll(sample.nowUs);
    wheelTest(motionAllowed, sample.nowUs);
  } else {
    static JetsonDrive drive;
    const bool autonomousAllowed = state == RcState::Armed && gate == OutputGate::Ready &&
                                   input.fault == InputFault::None && input.freshForArm && input.neutral();
    replyInProgress = serviceJetson(drive, autonomousAllowed, sample.nowUs);
    if constexpr (!monitorMode) {
      const float dt = std::min(static_cast<float>(intervalUs) * 1e-6f, 0.05f);
      if (drive.driving() && drive.navigating()) {
        applyWheelTargets(navigationWheelTargets(wheelMix, drive.motion()),
                          NAV_PWM, dt, sample.nowUs, NAV_RAMP_PER_SEC);
      } else if (drive.driving()) {
        applyWheelTargets(autoWheelTargets(wheelMix, drive.motion()),
                          AUTO_PWM, dt, sample.nowUs, AUTO_RAMP_PER_SEC);
      } else if (drive.armed() || drive.stopped() || !motionAllowed) {
        stopAll(sample.nowUs);
      } else {
        moveRover(motion, speedHigh, dt, sample.nowUs);
      }
    }
  }

  if constexpr (!monitorMode) {
    if (watchdogOk && esp_task_wdt_reset() != ESP_OK) {
      watchdogOk = false;
      stopAll(sample.nowUs);
    }
  }
  const auto reportedGate = checkOutputGate(sample, loopOk);
  const std::uint32_t nowMs = millis();
  if (!replyInProgress &&
      (state != previousState || reportedGate != previousGate || nowMs - previousLogMs >= DEBUG_INTERVAL_MS)) {
    previousState = state;
    previousGate = reportedGate;
    previousLogMs = nowMs;
    logStatus(sample, input, motion, horizontalControl.waitingForCenter(), speedHigh, state,
              reportedGate, peakLoopUs);
    peakLoopUs = 0;
  }
  delay(5);
}
