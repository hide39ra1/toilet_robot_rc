#!/usr/bin/env python3
"""Install and run Ubuntu desktop launchers for the editor and the robot."""

import argparse
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys

import yaml

from calibrate import CALIBRATION_PATH
from map_store import MapStore, atomic_write


HERE = Path(__file__).resolve().parent
APPS = {
    "edit": ("地図編集", "accessories-text-editor", "toilet-robot-map.desktop", 8787),
    "drive": ("地点指定走行", "applications-system", "toilet-robot-drive.desktop", 8788),
}
ROS_SHELL = 'source /opt/ros/jazzy/setup.bash && source "$1/install/setup.bash" && shift && exec "$@"'


def desktop_argument(argument):
    value = str(argument)
    escaped = "".join("\\" + char if char in '\\"$`' else char for char in value)
    escaped = (escaped.replace("\\", "\\\\").replace("%", "%%")
               .replace("\n", "\\n").replace("\r", "\\r").replace("\t", "\\t"))
    return f'"{escaped}"'


def desktop_entry(mode, arguments):
    title, icon, _, _ = APPS[mode]
    command = " ".join(desktop_argument(arg) for arg in (sys.executable, HERE / "launchers.py", mode, *arguments))
    return ("[Desktop Entry]\nType=Application\n"
            f"Name={title}\nIcon={icon}\nExec={command}\nTerminal=true\n")


def install(args):
    path = MapStore.open_saved(args.map).map_path
    numeric = (args.length, args.width, args.stop_margin)
    if any(not math.isfinite(value) or value <= 0 for value in numeric):
        raise ValueError("車体寸法と停止余裕には正の値を指定してください")
    data = Path(os.environ.get("XDG_DATA_HOME") or Path.home() / ".local" / "share")
    applications = data / "applications"
    applications.mkdir(parents=True, exist_ok=True)

    desktop = None
    if shutil.which("xdg-user-dir"):
        result = subprocess.run(["xdg-user-dir", "DESKTOP"], capture_output=True, text=True)
        candidate = Path(result.stdout.strip())
        if result.returncode == 0 and candidate.is_absolute() and candidate != Path.home() and candidate.is_dir():
            desktop = candidate

    for mode, (_, _, filename, _) in APPS.items():
        arguments = ["--map", path]
        if mode == "drive":
            arguments.extend(["--length", args.length, "--width", args.width,
                              "--stop-margin", args.stop_margin, "--ros-workspace", args.ros_workspace.resolve()])
        payload = desktop_entry(mode, arguments).encode("utf-8")
        atomic_write(applications / filename, payload)
        if desktop:
            shortcut = desktop / filename
            atomic_write(shortcut, payload)
            shortcut.chmod(0o700)
            if shutil.which("gio"):
                subprocess.run(["gio", "set", str(shortcut), "metadata::trusted", "true"],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    print("アプリ一覧に「地図編集」と「地点指定走行」を追加しました。")
    if desktop:
        print("デスクトップにも追加しました。起動を許可する表示が出た場合は、右クリックで「起動を許可」を選びます。")
    return 0


def launch(args):
    _, _, _, port = APPS[args.mode]
    url = f"http://127.0.0.1:{port}"
    if args.mode == "edit":
        command = [sys.executable, str(HERE / "edit_map.py"), "--saved", str(args.map)]
    else:
        ros = ["bash", "-c", ROS_SHELL, "地点指定走行", str(args.ros_workspace)]
        if not CALIBRATION_PATH.is_file():
            result = subprocess.run([*ros, sys.executable, str(HERE / "calibrate.py")])
            if result.returncode:
                return result.returncode
        command = [*ros, sys.executable, str(HERE / "drive.py"), "--map", str(args.map),
                   "--length", str(args.length), "--width", str(args.width), "--stop-margin", str(args.stop_margin)]

    print("終了するときは、この端末で Ctrl+C を押してください。", flush=True)
    heading = APPS[args.mode][0] + " " + url
    with subprocess.Popen(command, stdout=subprocess.PIPE, text=True, encoding="utf-8", errors="replace") as process:
        for line in process.stdout:
            print(line, end="", flush=True)
            if line.rstrip() == heading or line.startswith(heading + "  読み込んだ地図: "):
                try:
                    subprocess.Popen(["xdg-open", url], stdout=subprocess.DEVNULL,
                                     stderr=subprocess.DEVNULL, start_new_session=True)
                except OSError:
                    print(f"ブラウザで {url} を開いてください。", flush=True)
        return process.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="mode", required=True)
    for mode in ("install", *APPS):
        options = modes.add_parser(mode)
        options.add_argument("--map", required=True, type=Path)
        if mode != "edit":
            options.add_argument("--length", required=True, type=float)
            options.add_argument("--width", required=True, type=float)
            options.add_argument("--stop-margin", required=True, type=float)
            options.add_argument("--ros-workspace", type=Path, default=Path.home() / "toilet_robot_ros2")
    args = parser.parse_args()
    try:
        status = install(args) if args.mode == "install" else launch(args)
    except KeyboardInterrupt:
        return 130
    except (OSError, KeyError, ValueError, yaml.YAMLError) as error:
        print(error, file=sys.stderr)
        status = 1
    if status and args.mode != "install" and sys.stdin.isatty():
        try:
            input("起動に失敗しました。Enter を押して閉じます。")
        except (EOFError, KeyboardInterrupt):
            pass
    return status


if __name__ == "__main__":
    raise SystemExit(main())
