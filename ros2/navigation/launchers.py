#!/usr/bin/env python3
"""Install and run Ubuntu desktop launchers for mapping, editing and driving."""

import argparse
from html import escape
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys

import yaml

from calibrate import CALIBRATION_PATH
from map_store import MapStore, NotSavedMap, atomic_write
from nav_config import VEHICLE_LENGTH, VEHICLE_WIDTH
from runtime import install_shutdown_signals


HERE = Path(__file__).resolve().parent
APPS = {
    "mapping": ("LiDARマッピング", "applications-science", "toilet-robot-mapping.desktop", None),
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
    numeric = (args.length, args.width)
    if any(not math.isfinite(value) or value <= 0 for value in numeric):
        raise ValueError("車体寸法には正の値を指定してください")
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
        arguments = ["--map", args.map.resolve()] if mode != "mapping" and args.map else []
        if mode == "drive":
            arguments.extend(["--length", args.length, "--width", args.width,
                              "--ros-workspace", args.ros_workspace.resolve()])
        payload = desktop_entry(mode, arguments).encode("utf-8")
        atomic_write(applications / filename, payload)
        if desktop:
            shortcut = desktop / filename
            atomic_write(shortcut, payload)
            shortcut.chmod(0o700)
            if shutil.which("gio"):
                subprocess.run(["gio", "set", str(shortcut), "metadata::trusted", "true"],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    print("アプリ一覧に「LiDARマッピング」「地図編集」「地点指定走行」を追加しました。")
    if desktop:
        print("デスクトップにも追加しました。起動を許可する表示が出た場合は、右クリックで「起動を許可」を選びます。")
    return 0


def pick_map(mode, initial):
    zenity = shutil.which("zenity")
    if zenity is None:
        raise OSError("ファイル選択にZenityが必要です。sudo apt install zenity を実行してください")
    if initial is None or not initial.is_file():
        saved_root = Path.home() / ".toilet-robot-navigation"
        maps = (path for path in saved_root.glob("*/map.yaml") if path.is_file())
        initial = max(maps, key=lambda path: path.stat().st_mtime_ns, default=None)
    filename_args = ["--filename", str(initial)] if initial else []
    title = "編集する元の地図または編集済み地図を選択" if mode == "edit" else "走行に使う編集済み地図を選択"
    while True:
        result = subprocess.run(
            [zenity, "--file-selection", "--title", title, *filename_args,
             "--file-filter=地図のYAML | *.yaml *.yml"], capture_output=True, encoding="utf-8")
        if result.returncode == 1:
            return None
        if result.returncode:
            raise OSError(result.stderr.strip() or "ファイル選択画面を開けませんでした")
        selected = Path(result.stdout.rstrip("\r\n"))
        filename_args = ["--filename", str(selected)]
        try:
            selected = selected.resolve(strict=True)
            try:
                store = MapStore.open_saved(selected)
            except NotSavedMap:
                if mode == "edit":
                    return selected, "--map"
                raise
            return store.map_path, "--saved" if mode == "edit" else "--map"
        except (OSError, KeyError, ValueError, yaml.YAMLError) as error:
            subprocess.run([zenity, "--error", "--text", escape(str(error))])


def launch_mapping():
    # Keep the terminal attached so Enter and q reach the mapping script.
    with subprocess.Popen(["bash", str(HERE.parent / "start_mapping.sh")]) as process:
        try:
            return process.wait()
        except KeyboardInterrupt:
            if process.poll() is None:
                process.terminate()
            process.wait()
            raise


def launch(args, selection):
    _, _, _, port = APPS[args.mode]
    url = f"http://127.0.0.1:{port}"
    map_path, map_option = selection
    if args.mode == "edit":
        command = [sys.executable, str(HERE / "edit_map.py"), map_option, str(map_path)]
    else:
        ros = ["bash", "-c", ROS_SHELL, "地点指定走行", str(args.ros_workspace)]
        if not CALIBRATION_PATH.is_file():
            with subprocess.Popen([*ros, sys.executable, str(HERE / "calibrate.py")]) as calibration:
                try:
                    result = calibration.wait()
                except KeyboardInterrupt:
                    if calibration.poll() is None:
                        calibration.send_signal(signal.SIGTERM)
                    calibration.wait()
                    raise
            if result:
                return result
        command = [*ros, sys.executable, str(HERE / "drive.py"), map_option, str(map_path),
                   "--length", str(args.length), "--width", str(args.width)]

    print("終了するときは、この端末で Ctrl+C を押してください。", flush=True)
    heading = APPS[args.mode][0] + " " + url
    with subprocess.Popen(command, stdout=subprocess.PIPE, text=True, encoding="utf-8",
                          errors="replace", start_new_session=True) as process:
        try:
            for line in process.stdout:
                print(line, end="", flush=True)
                if line.rstrip() == heading or line.startswith(heading + "  読み込んだ地図: "):
                    try:
                        subprocess.Popen(["xdg-open", url], stdout=subprocess.DEVNULL,
                                         stderr=subprocess.DEVNULL, start_new_session=True)
                    except OSError:
                        print(f"ブラウザで {url} を開いてください。", flush=True)
            return process.wait()
        except KeyboardInterrupt:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
            process.wait()
            raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="mode", required=True)
    for mode in ("install", *APPS):
        options = modes.add_parser(mode)
        if mode == "mapping":
            continue
        options.add_argument("--map", type=Path, help="initial file shown in the map chooser")
        if mode != "edit":
            options.add_argument("--length", default=VEHICLE_LENGTH, type=float)
            options.add_argument("--width", default=VEHICLE_WIDTH, type=float)
            # Existing desktop entries can still pass this argument.
            options.add_argument("--stop-margin", type=float, default=argparse.SUPPRESS, help=argparse.SUPPRESS)
            options.add_argument("--ros-workspace", type=Path, default=Path.home() / "toilet_robot_ros2")
    args = parser.parse_args()
    try:
        if args.mode == "install":
            return install(args)
        if args.mode == "mapping":
            status = launch_mapping()
        else:
            selection = pick_map(args.mode, args.map)
            status = launch(args, selection) if selection is not None else 0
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
    install_shutdown_signals()
    raise SystemExit(main())
