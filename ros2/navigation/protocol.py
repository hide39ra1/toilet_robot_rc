"""Convert ROS axes into the bounded USB navigation command."""

import math


ESP32 = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5CF9123336-if00"
NAV_MAX_PWM = 1.0


def drive_command(velocity, limits, min_pwm=0.0):
    forward, left, ccw = velocity
    if not all(map(math.isfinite, velocity)) or forward < -0.001:
        raise ValueError("後退または無効な速度指令を受信しました")

    axes = [max(0.0, forward) / limits[0], -left / limits[1], -ccw / limits[2]]
    axes = [max(-1.0, min(1.0, axis)) for axis in axes]
    total = sum(map(abs, axes))
    if total < 0.01:
        return b"NAV DRIVE 0 0 0\n"
    # In this X layout the largest wheel target is the sum of the axis magnitudes.
    floor = min_pwm / NAV_MAX_PWM
    if total < floor:
        axes = [axis * floor / total for axis in axes]
    units = [round(1000 * axis) for axis in axes]
    shortfall = round(1000 * floor) - sum(map(abs, units))
    if shortfall > 0:
        peak_axis = max(range(len(axes)), key=lambda index: abs(axes[index]))
        units[peak_axis] += shortfall if axes[peak_axis] > 0 else -shortfall
    x, y, yaw = units
    return f"NAV DRIVE {x} {y} {yaw}\n".encode("ascii")


def command_axes(command):
    return tuple(map(int, command.split()[2:]))


def estimated_motion(command, limits):
    x, right, clockwise = command_axes(command)
    # The manual low mode used for calibration applies 80% to translation and
    # 64% to a pure turn. Use the wire command after the minimum PWM boost.
    return (x * limits[0] / 800, -right * limits[1] / 800, -clockwise * limits[2] / 640)
