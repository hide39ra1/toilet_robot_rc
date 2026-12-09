"""Read ROS map exports and write an independent edited trinary map."""

import base64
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
        self.original = bytes(pixels).translate(classes.ljust(256, b"\x02"))
        source_id = hashlib.sha256(metadata + b"\0" + picture).hexdigest()[:20]
        self.directory = Path(root).resolve() / source_id
        self.directory.mkdir(parents=True, exist_ok=True)
        self.map_path = self.directory / "map.yaml"
        self.goals_path = self.directory / "stations.json"
        self.cells = self.original
        self.revision = ""
        if self.map_path.exists():
            saved = yaml.safe_load(self.map_path.read_text(encoding="utf-8"))
            if not re.fullmatch(r"map-[0-9a-f]{64}\.pgm", saved["image"]):
                raise ValueError("編集済み地図の画像名が不正です")
            width, height, _, encoded = read_pgm((self.directory / saved["image"]).read_bytes())
            if (width, height, saved["resolution"], tuple(saved["origin"])) != (
                    self.width, self.height, self.resolution, self.origin):
                raise ValueError("編集済み地図の寸法または原点が元の地図と一致しません")
            decoding = {254: FREE, 0: WALL, 128: UNKNOWN}
            self.cells = bytes(decoding[value] for value in encoded)
            self.revision = hashlib.sha256(self.cells).hexdigest()
            if saved["image"] != f"map-{self.revision}.pgm":
                raise ValueError("編集済み地図の画像が保存時の内容と一致しません")
        else:
            self.save_map(self.cells)
        self.goals = json.loads(self.goals_path.read_text(encoding="utf-8")) if self.goals_path.exists() else {}

    def save_map(self, cells):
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
                "edited": self.cells != self.original}
