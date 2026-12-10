#!/usr/bin/env python3
"""Check the ESP32 USB link and navigation authorization without commanding motion."""

import argparse
import time

from protocol import ESP32
from runtime import install_shutdown_signals, lock_robot


def check_replies(port, timeout=1.0):
    results = {}
    receiver = b""
    try:
        for command, expected in (
            (b"PING", (b"PONG",)),
            (b"NAV ARM", (b"AUTO ARMED", b"AUTO DENIED")),
        ):
            buffer = b""
            port.reset_input_buffer()
            start = time.monotonic()
            port.write(b"\n" + command + b"\n")
            results[command] = (None, None)
            while time.monotonic() - start < timeout:
                *lines, buffer = (buffer + port.read(port.in_waiting or 1)).split(b"\n")
                reply = None
                for line in lines:
                    line = line.strip()
                    if line.startswith(b"RC:"):
                        receiver = line
                    elif line in expected:
                        reply = line
                if reply is not None:
                    results[command] = (reply, round((time.monotonic() - start) * 1000))
                    break
                buffer = buffer[-512:]
    finally:
        port.write(b"\nAUTO STOP\n")
    return results, receiver


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--serial", default=ESP32)
    args = parser.parse_args()
    try:
        from serial import Serial

        with lock_robot(), Serial(args.serial, 115200, timeout=0.05, write_timeout=0.5, exclusive=True) as port:
            time.sleep(1.0)
            results, receiver = check_replies(port)
    except KeyboardInterrupt:
        return 130
    except (ImportError, OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")

    for command, (reply, milliseconds) in results.items():
        outcome = f"{reply.decode()} ({milliseconds} ms)" if reply else "応答なし"
        print(f"{command.decode()} → {outcome}")
    if receiver:
        print(receiver.decode(errors="replace"))
    return 0


if __name__ == "__main__":
    install_shutdown_signals()
    raise SystemExit(main())
