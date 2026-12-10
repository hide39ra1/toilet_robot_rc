"""Keep the Jetson tools from starting competing ROS stacks."""

import os
from pathlib import Path
import signal
from subprocess import TimeoutExpired

from map_store import exclusive_lock


DATA_DIRECTORY = Path.home() / ".toilet-robot-navigation"


def lock_robot():
    DATA_DIRECTORY.mkdir(parents=True, exist_ok=True)
    return exclusive_lock(DATA_DIRECTORY / ".robot.lock",
                          "走行用または速度計測が起動中です。先に終了してください")


def stop_ros_group(process):
    if process.poll() is not None:
        return
    try:
        os.killpg(process.pid, signal.SIGINT)
        process.wait(timeout=6)
    except ProcessLookupError:
        process.wait()
    except TimeoutExpired:
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        process.wait()


def install_shutdown_signals():
    signals = [signal.SIGINT, signal.SIGTERM]
    if hasattr(signal, "SIGHUP"):
        signals.append(signal.SIGHUP)

    def shutdown(*_):
        # Avoid interrupting cleanup when the terminal sends several signals.
        for signum in signals:
            signal.signal(signum, signal.SIG_IGN)
        raise KeyboardInterrupt

    for signum in signals:
        signal.signal(signum, shutdown)
