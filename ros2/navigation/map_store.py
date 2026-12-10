"""Read ROS map exports and write an independent edited trinary map."""

import base64
from contextlib import contextmanager
import hashlib
import json
import math
import os
from pathlib import Path
import re
from tempfile import NamedTemporaryFile

import yaml


FREE, WALL, UNKNOWN = range(3)
STATIONS = ("station", "a", "b")
MAX_CELLS = 2_000_000
_TOKEN = re.compile(rb"\s+|#[^\r\n]*|[^\s#]+")


class NotSavedMap(ValueError):
    """The selected file does not identify an editor output map."""


@contextmanager
def exclusive_lock(path, busy_message):
    with path.open("ab") as stream:
        stream.seek(0)
        try:
            if os.name == "nt":
                import msvcrt
                msvcrt.locking(stream.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                from fcntl import flock, LOCK_EX, LOCK_NB
                flock(stream.fileno(), LOCK_EX | LOCK_NB)
        except OSError as error:
            raise ValueError(busy_message) from error
        yield


def lock_map(path):
    """Keep an edited map stable while Nav2 is using it."""
    return exclusive_lock(path.with_name(".map.lock"),
                          "地図を使用中です。走行用を終了してから保存してください")


def atomic_write(path, data):
    """Publish complete files on the same filesystem."""
    temporary = None
    try:
        with NamedTemporaryFile(dir=path.parent, delete=False) as stream:
            temporary = Path(stream.name)
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
        temporary.replace(path)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def read_pgm(data):
    offset = 0

    def token():
        nonlocal offset
        while match := _TOKEN.match(data, offset):
            value = match.group()
            offset = match.end()
            if not value.isspace() and not value.startswith(b"#"):
                return value
        raise ValueError("PGMのヘッダーまたは画像が途中で切れています")

    kind = token()
    width, height, maximum = (int(token()) for _ in range(3))
    size = width * height
    if width <= 0 or height <= 0 or size > MAX_CELLS or not 0 < maximum <= 255:
        raise ValueError("対応する地図は8ビットPGMで、200万セル以内です")
    if kind == b"P5":
        separator = data[offset:offset + 1]
        if not separator or not separator.isspace():
            raise ValueError("PGMの区切りが不正です")
        if data[offset:offset + 2] == b"\r\n":
            offset += 1
        values = data[offset + 1:]
    elif kind == b"P2":
        values = bytes(int(token()) for _ in range(size))
    else:
        raise ValueError("地図画像はPGM（P5またはP2）にしてください")
    if len(values) != size or max(values) > maximum:
        raise ValueError("PGMの寸法と画像データが一致しません")
    return width, height, maximum, values


class MapStore:
    def __init__(self, source, root):
        self.source = Path(source).resolve(strict=True)
        metadata = self.source.read_bytes()
        config = yaml.safe_load(metadata)
        if not isinstance(config, dict) or config.get("mode", "trinary") != "trinary":
            raise ValueError("ROS 2で保存したtrinary形式のmap.yamlを選んでください")
        picture = (self.source.parent / config["image"]).read_bytes()
        self.width, self.height, maximum, pixels = read_pgm(picture)
        self.resolution = float(config["resolution"])
        self.origin = tuple(map(float, config["origin"]))
        negate = int(config["negate"])
        free, occupied = (float(config[key]) for key in ("free_thresh", "occupied_thresh"))
        if (not math.isfinite(self.resolution) or self.resolution <= 0
                or len(self.origin) != 3 or not all(map(math.isfinite, self.origin))
                or negate not in (0, 1) or not 0 <= free < occupied <= 1):
            raise ValueError("地図の縮尺・原点・占有閾値を確認してください")
        probabilities = [value / maximum if negate else 1 - value / maximum
                         for value in range(maximum + 1)]
        classes = bytes(WALL if value >= occupied else FREE if value <= free else UNKNOWN
                        for value in probabilities)
        source_id = hashlib.sha256(metadata + b"\0" + picture).hexdigest()[:20]
        self.directory = Path(root).resolve() / source_id
        self.directory.mkdir(parents=True, exist_ok=True)
        self.map_path = self.directory / "map.yaml"
        self.goals_path = self.directory / "stations.json"
        self.cells = bytes(pixels).translate(classes.ljust(256, b"\x02"))
        self.editable = True
        self.revision = ""
        if not self.map_path.exists():
            with lock_map(self.map_path):
                if not self.map_path.exists():
                    self.save_map(self.cells)
        self.reload()

    @classmethod
    def open_saved(cls, path, *, editable=False):
        """Open the existing map and stations in place."""
        store = cls.__new__(cls)
        store.source = store.map_path = Path(path).resolve(strict=True)
        store.directory = store.map_path.parent
        store.goals_path = store.directory / "stations.json"
        store.width = None
        store.editable = editable
        store.reload()
        return store

    def reload(self):
        saved = yaml.safe_load(self.map_path.read_text(encoding="utf-8"))
        if not isinstance(saved, dict) or not re.fullmatch(r"map-[0-9a-f]{64}\.pgm", str(saved.get("image"))):
            raise NotSavedMap("地図編集用が保存した map.yaml を選んでください")
        if (saved.get("mode") != "trinary"
                or saved.get("negate") != 0 or saved.get("occupied_thresh") != 0.65
                or saved.get("free_thresh") != 0.196):
            raise ValueError("編集済み地図の形式または占有閾値が不正です")
        width, height, maximum, encoded = read_pgm((self.directory / saved["image"]).read_bytes())
        geometry = (width, height, float(saved["resolution"]), tuple(map(float, saved["origin"])))
        if self.width is not None and geometry != (self.width, self.height, self.resolution, self.origin):
            raise ValueError("編集済み地図の寸法または原点が読み込み時の地図と一致しません")
        if (maximum != 255 or
                not math.isfinite(geometry[2]) or geometry[2] <= 0
                or len(geometry[3]) != 3 or not all(map(math.isfinite, geometry[3]))):
            raise ValueError("編集済み地図の画像または座標が不正です")
        decoding = {254: FREE, 0: WALL, 128: UNKNOWN}
        try:
            cells = bytes(decoding[value] for value in encoded)
        except KeyError as error:
            raise ValueError("編集済み地図に未対応のピクセルがあります") from error
        revision = hashlib.sha256(cells).hexdigest()
        if saved["image"] != f"map-{revision}.pgm":
            raise ValueError("編集済み地図の画像が保存時の内容と一致しません")
        self.width, self.height, self.resolution, self.origin = geometry
        self.cells, self.revision = cells, revision
        self.goals = json.loads(self.goals_path.read_text(encoding="utf-8")) if self.goals_path.exists() else {}
        if not isinstance(self.goals, dict):
            raise ValueError("stations.json の内容が不正です")

    def save_map(self, cells):
        if not self.editable:
            raise ValueError("地図の変更は地図編集用で行ってください")
        if len(cells) != self.width * self.height or any(value > UNKNOWN for value in cells):
            raise ValueError("セルは通行可・壁・未確認のいずれかにしてください")
        digest = hashlib.sha256(cells).hexdigest()
        if digest == self.revision:
            return
        image = f"map-{digest}.pgm"
        pixels = cells.translate(bytes([254, 0, 128]).ljust(256, b"\x80"))
        atomic_write(self.directory / image, f"P5\n{self.width} {self.height}\n255\n".encode() + pixels)
        config = {"image": image, "mode": "trinary", "resolution": self.resolution,
                  "origin": list(self.origin), "negate": 0, "occupied_thresh": 0.65, "free_thresh": 0.196}
        atomic_write(self.map_path, yaml.safe_dump(config, sort_keys=False).encode())
        self.cells, self.revision = cells, digest

    def save_goal(self, name, column, row, heading):
        if not self.editable:
            raise ValueError("地点の変更は地図編集用で行ってください")
        if name not in STATIONS or type(column) is not int or type(row) is not int:
            raise ValueError("地点とセルを確認してください")
        if not self.is_free(column, row) or not isinstance(heading, (int, float)) or not math.isfinite(heading):
            raise ValueError("地点は通行できるセルに、向きを指定して登録してください")
        goals = {**self.goals, name: {"column": column, "row": row, "heading": math.remainder(heading, math.tau)}}
        atomic_write(self.goals_path, (json.dumps(goals, indent=2) + "\n").encode())
        self.goals = goals

    def is_free(self, column, row):
        return 0 <= column < self.width and 0 <= row < self.height and self.cells[row * self.width + column] == FREE

    def pose(self, name):
        point = self.goals.get(name)
        if point is None or not self.is_free(point["column"], point["row"]):
            raise ValueError("地点を通行できるセルに登録してください")
        ox, oy, angle = self.origin
        x = (point["column"] + 0.5) * self.resolution
        y = (self.height - point["row"] - 0.5) * self.resolution
        return (ox + x * math.cos(angle) - y * math.sin(angle),
                oy + x * math.sin(angle) + y * math.cos(angle),
                math.remainder(angle + point["heading"], math.tau))

    def cell_pose(self, x, y, heading):
        ox, oy, angle = self.origin
        dx, dy = x - ox, y - oy
        return {"column": (dx * math.cos(angle) + dy * math.sin(angle)) / self.resolution,
                "row": self.height - (-dx * math.sin(angle) + dy * math.cos(angle)) / self.resolution,
                "heading": heading - angle}

    def snapshot(self):
        return {"width": self.width, "height": self.height, "resolution": self.resolution,
                "origin": self.origin, "revision": self.revision, "source": self.source.name,
                "cells": base64.b64encode(self.cells).decode("ascii"), "goals": self.goals,
                "path": str(self.map_path)}
