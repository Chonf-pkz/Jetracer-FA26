"""Metric SVG import and collision masks for the supplied Smart City layout."""

from dataclasses import dataclass
from pathlib import Path
import json
import math
import re
import xml.etree.ElementTree as ET

import cv2
import numpy as np
from resvg_py import svg_to_bytes

HERE = Path(__file__).resolve().parent
DEFAULT_CONFIG = HERE / "config.json"
SVG_NS = "{http://www.w3.org/2000/svg}"


def load_config(path=DEFAULT_CONFIG):
    path = Path(path).resolve()
    config = json.loads(path.read_text(encoding="utf-8"))
    if "base" in config:  # a calibrated file lists only what differs from its base, one level deep
        merged = json.loads((path.parent / config.pop("base")).read_text(encoding="utf-8"))
        for key, value in config.items():
            merged[key] = {**merged[key], **value} if isinstance(value, dict) and key in merged else value
        config = merged
    config["svg"] = path.parent / config["svg"]
    return config


def meters(value):
    match = re.fullmatch(r"([\d.]+)\s*(mm|cm|m|in|pt)", value or "")
    if match is None:
        return None
    return float(match[1]) * {"mm": .001, "cm": .01, "m": 1., "in": .0254, "pt": .0254 / 72}[match[2]]


@dataclass
class Layout:
    width: float
    height: float
    scale: float
    texture: np.ndarray
    drivable: np.ndarray
    off_road_px: np.ndarray
    yellow: np.ndarray
    junctions: dict
    stop_bars: int
    meters_per_unit: float

    @classmethod
    def load(cls, config):
        root = ET.parse(config["svg"]).getroot()
        x, y, units_w, units_h = map(float, root.attrib["viewBox"].replace(",", " ").split())
        width, height = meters(root.get("width")), meters(root.get("height"))
        reference = config.get("board_width_override_m")
        if reference is not None:
            width, height = float(reference), float(reference) * units_h / units_w
        if not width or not height or width <= 0 or height <= 0:
            raise ValueError("SVG needs physical dimensions or board_width_override_m")
        if not math.isclose(width / units_w, height / units_h, rel_tol=1e-6):
            raise ValueError("SVG physical dimensions and viewBox have different aspect ratios")
        layer_ids = {element.get("id"): element for element in root if element.get("id")}
        road = layer_ids.get("road")
        if road is None:
            raise ValueError("Expected the Smart City SVG road layer")
        # The two interior island rectangles bound the one-way four-arm junctions.
        islands = [element for element in road if element.tag == SVG_NS + "rect"]
        island = min(islands, key=lambda element: float(element.get("y")))
        left = float(island.get("x"))
        right = left + float(island.get("width"))
        factor = width / units_w
        lane = 400 * factor
        center_y = (float(island.get("y")) + float(island.get("height")) + 200 - y) * factor
        junctions = {"A": ((left - x) * factor - lane / 2, center_y),
                     "B": ((right - x) * factor + lane / 2, center_y)}
        scale = float(config["texture_px_per_m"])
        raster_w, raster_h = round(width * scale), round(height * scale)
        root.set("width", str(raster_w))
        root.set("height", str(raster_h))
        # Resvg handles the circular arcs, clipping, dashes, and visible print layers.
        # Do not pass attachment metadata or external resources to the renderer.
        for child in list(root):
            if child.tag.split("}")[-1] in ("metadata", "namedview", "desc", "title"):
                root.remove(child)
        texture = rasterize(root)
        mask_svg = ET.Element(SVG_NS + "svg", root.attrib)
        mask_svg.append(road)
        # Painted crosswalks/stop bars overlay road, so the clean road mask excludes them.
        # Resvg leaves the exterior transparent. Its alpha makes outside distinct from black road.
        road_png = svg_to_bytes(svg_string=ET.tostring(mask_svg, encoding="unicode"))
        rgba = cv2.imdecode(np.frombuffer(road_png, np.uint8), cv2.IMREAD_UNCHANGED)
        gray = rgba[:, :, :3].min(axis=2)
        alpha = rgba[:, :, 3] if rgba.shape[2] == 4 else np.full_like(gray, 255)
        drivable = (gray < 128) & (alpha >= 128)
        off_road = cv2.distanceTransform((~drivable).astype(np.uint8), cv2.DIST_L2, 5)
        red, green, blue = texture.transpose(2, 0, 1)
        yellow = (red > 180) & (green > 130) & (blue < 130) & drivable
        stop_group = layer_ids.get("stop-bars")
        if stop_group is None:
            stop_group = next(element for element in root
                              if any(value.endswith("Stop bars") for value in element.attrib.values()))
        return cls(width, height, scale, texture, drivable, off_road, yellow,
                   junctions, len(stop_group), factor)

    def distance_off_road(self, point):
        x, y = np.rint(point * self.scale).astype(int)
        return float(self.off_road_px[y, x]) / self.scale

    def contact(self, corners, two_way):
        pixels = np.rint(np.asarray(corners) * self.scale).astype(np.int32)
        x, y = pixels.min(axis=0)
        far_x, far_y = pixels.max(axis=0) + 1
        h, w = self.drivable.shape
        if x < 0 or y < 0 or far_x > w or far_y > h:
            return True, True
        mask = np.zeros((far_y - y, far_x - x), dtype=np.uint8)
        cv2.fillConvexPoly(mask, pixels - (x, y), 1)
        road = self.drivable[y:far_y, x:far_x]
        line = not road[mask > 0].all()
        if two_way:
            line |= bool(np.any(mask & self.yellow[y:far_y, x:far_x]))
        return line, False


def rasterize(root):
    png = svg_to_bytes(svg_string=ET.tostring(root, encoding="unicode"))
    pixels = cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_COLOR)
    return cv2.cvtColor(pixels, cv2.COLOR_BGR2RGB)

