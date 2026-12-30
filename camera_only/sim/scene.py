"""Shared 3D geometry for the camera renderer and glTF export."""

from dataclasses import dataclass
import math

import cv2
import numpy as np

HEADINGS = {"east": 0., "south": math.pi / 2, "west": math.pi, "north": -math.pi / 2}
TURNS = {"left": -1, "straight": 0, "right": 1}
LENS = {"red": (245, 25, 15), "dark": (21, 22, 25), "green": (93, 245, 40)}
WHITE = (225, 224, 214)
ALUMINUM = (157, 166, 173)


def direction(yaw):
    return np.array((math.cos(yaw), math.sin(yaw)))


def footprint(xy, yaw, front, rear, width):
    forward = direction(yaw)
    right = direction(yaw + math.pi / 2)
    return np.asarray(xy) + np.array([
        front * forward - width / 2 * right, front * forward + width / 2 * right,
        -rear * forward + width / 2 * right, -rear * forward - width / 2 * right,
    ])


@dataclass
class Face:
    vertices: np.ndarray
    color: tuple
    name: str
    signal_axis: int = -1
    sort_origin: np.ndarray | None = None

    def rgb(self, phase):
        if self.signal_axis < 0:
            return self.color
        state = phase if self.signal_axis == 0 else {"green": "red", "red": "green", "dark": "dark"}[phase]
        return LENS[state]


def rectangle(center, along, up, half_width, half_height):
    return np.array([center + x * along * half_width + y * up * half_height
                     for x, y in ((-1,-1), (1,-1), (1,1), (-1,1))])


class Scene:
    def __init__(self, layout, config, scenario, seed):
        self.faces = []
        self.solids = []
        self.config = config
        self.scenario = scenario
        self.lighting = float(scenario.get("lighting", 1.0))
        self.glare = scenario.get("glare", [])
        self.light = scenario.get("signal_offset_s") is not None
        if self.light:
            phases = scenario.get("signal_phases", config["signal"]["phases"])
            if not phases or any(color not in LENS or duration <= 0 for color, duration in phases):
                raise ValueError("Signal phases require positive durations and red, dark or green")
        self.approach = HEADINGS[scenario["approach"]]
        self.junction = layout.junctions.get(scenario.get("junction"))
        rng = np.random.default_rng(seed)
        w, h = layout.width, layout.height
        self.box("Lab wall north", (w / 2, -2.4, 1.1), (w + 5, .12, 2.2), (103, 112, 150))
        self.box("Lab wall south", (w / 2, h + 2.4, 1.1), (w + 5, .12, 2.2), (148, 149, 146))
        self.box("Lab wall west", (-2.4, h / 2, 1.1), (.12, h + 5, 2.2), (122, 133, 172))
        self.box("Lab wall east", (w + 2.4, h / 2, 1.1), (.12, h + 5, 2.2), (162, 156, 147))
        self.box("Lab cabinet", (w + 0.92, h * .77, .57), (.45, .9, 1.14), (152, 139, 116), solid=True)
        self.box("Lab window", (w * .63, -2.32, 1.22), (2.0, .02, 1.45), (214, 225, 233))
        for x in np.linspace(w * .63 - .9, w * .63 + .9, 4):
            self.box("Window mullion", (x, -2.30, 1.22), (.023, .02, 1.45), (135, 137, 142))
        for x, y, length, width, height, rgb in scenario.get("clutter", []):
            self.box("Outside object", (x, y, height / 2), (length, width, height), tuple(rgb), solid=True)
        if self.junction is not None:
            junction = np.asarray(self.junction)
            forward = direction(self.approach)
            right = direction(self.approach + math.pi / 2)
            # Printed crosswalks stay in the texture. The removable mandatory sign faces the entry.
            lateral = scenario.get("sign_right_m")
            if lateral is None:
                lateral = .27 + rng.uniform(-.012, .012)
            xy = junction + right * lateral - forward * (.49 + scenario.get("sign_offset_m", 0.0))
            self.sign_xy = xy.copy()
            self.sign(xy, self.approach, scenario["turn"])
            if "forbidden" in scenario:
                branch = self.approach + TURNS[scenario["forbidden"]] * math.pi / 2
                self.sign(junction + direction(branch) * .55 + direction(branch + math.pi / 2) * .29,
                          branch, "no_entry")
            if self.light:
                self.gantry(junction + np.asarray(scenario.get("gantry_offset_m", [0., 0.])))
        for kind, x, y, angle_deg in scenario.get("extra_signs", []):
            self.sign((x, y), math.radians(angle_deg), kind)

    def box(self, name, center, size, color, yaw=0., solid=False):
        x, y, z = center
        length, width, height = size
        xy = footprint((x, y), yaw, length / 2, length / 2, width)
        bottom = np.column_stack((xy, np.full(4, z - height / 2)))
        top = np.column_stack((xy, np.full(4, z + height / 2)))
        self.faces.append(Face(top, color, name))
        self.faces.append(Face(bottom[::-1], scaled(color, .55), name))
        for index, shade in enumerate((.74, .84, .64, .91)):
            end = (index + 1) % 4
            self.faces.append(Face(np.array([bottom[index], bottom[end], top[end], top[index]]),
                                   scaled(color, shade), name))
        if solid:
            self.solids.append(xy.astype(np.float32))

    def wall(self, name, points, height, color, thickness=.01, step=.15):
        """Upright panel along a polyline. Short pieces keep the painter's depth order right."""
        for a, b in zip(points[:-1], points[1:]):
            a, b = np.asarray(a, float), np.asarray(b, float)
            length = np.linalg.norm(b - a)
            if length < 1e-6:
                continue
            count = max(1, math.ceil(length / step))
            along = (b - a) / length
            side = np.array((-along[1], along[0])) * thickness / 2
            for i in range(count):
                p, q = a + (b - a) * i / count, a + (b - a) * (i + 1) / count
                shade = .72 + .22 * abs(along[0])
                self.faces.append(Face(np.array([(*p, 0.), (*q, 0.), (*q, height), (*p, height)]),
                                       scaled(color, shade), name))
                self.solids.append(np.array([p - side, q - side, q + side, p + side], np.float32))

    def disk(self, name, center, across, radius, color, signal_axis=-1, sort_origin=None):
        theta = np.linspace(0, 2 * math.pi, 20, endpoint=False)
        points = center + radius * (np.cos(theta)[:, None] * across + np.sin(theta)[:, None] * [0, 0, 1])
        self.faces.append(Face(points, color, name, signal_axis, sort_origin))
        return points

    def sign(self, xy, yaw, kind):
        settings = self.config["sign"]
        radius = settings["diameter_m"] / 2
        z = settings["center_height_m"]
        depth = settings["plate_depth_m"]
        base = settings["base_size_m"]
        thickness = settings.get("base_thickness_m", .008)
        stem_width = settings.get("stem_width_m", .014)
        self.box("Sign foam base", (*xy, thickness / 2), (base, base, thickness), WHITE, yaw, solid=True)
        stem_xy = np.asarray(xy) + direction(yaw) * (depth / 2 + .002)
        stem_height = z + .8 * radius
        self.box("Sign wood stem", (*stem_xy, stem_height / 2), (.004, stem_width, stem_height),
                 (177, 144, 95), yaw)
        forward = np.r_[direction(yaw), 0.]
        across = np.r_[direction(yaw + math.pi / 2), 0.]
        center = np.array([*xy, z])
        rear = self.disk("Sign foam back", center + forward * depth / 2, across, radius, WHITE)
        front_center = center - forward * depth / 2
        front = self.disk("Sign rim", front_center, across, radius, WHITE, sort_origin=front_center)
        for i in range(len(front)):
            j = (i + 1) % len(front)
            self.faces.append(Face(np.array([front[i], rear[i], rear[j], front[j]]), WHITE, "Sign edge"))
        self.disk(kind + " sign", front_center - forward * .0005, across, radius * .95,
                  (185, 27, 23) if kind == "no_entry" else (20, 82, 159), sort_origin=front_center)
        origin = front_center - forward * .001
        for polygon in sign_symbol(kind):
            polygon = np.array(polygon)
            vertices = origin + radius * (polygon[:, :1] * across + polygon[:, 1:] * [0, 0, 1])
            self.faces.append(Face(vertices, WHITE, kind + " symbol", sort_origin=front_center))

    def gantry(self, junction):
        s = self.config["signal"]
        span, height, post = s["half_span_m"], s["frame_height_m"], s["post_size_m"]
        for dx in (-span, span):
            for dy in (-span, span):
                xy = junction + (dx, dy)
                self.box("Gantry post shoe", (*xy, .009), (.037, .037, .018), (24, 24, 29), solid=True)
                self.box("Gantry aluminum post", (*xy, height / 2), (post, post, height), ALUMINUM)
        for sign in (-1, 1):
            self.box("Gantry crossbeam", (*(junction + (0, sign * span)), height),
                     (2 * span + post, post, post), ALUMINUM)
            self.box("Gantry crossbeam", (*(junction + (sign * span, 0)), height),
                     (post, 2 * span + post, post), ALUMINUM)
        self.box("White controller case", (*(junction + (span - .07, -span)), height + .035),
                 (.16, .086, .058), (218, 216, 209))
        for i in range(4):
            yaw = self.approach + i * math.pi / 2
            forward = direction(yaw)
            across2d = direction(yaw + math.pi / 2)
            xy = junction - span * forward + s["roadside_offset_m"] * across2d
            z = s["lens_height_m"]
            diameter = s["lens_diameter_m"]
            across = np.r_[across2d, 0.]
            hang = height - z
            self.box("Lens drop wire", (*xy, z + hang / 2), (.007, .007, hang), (52, 46, 35))
            self.box("Lens housing", (*xy, z), (.023, diameter, diameter), (24, 27, 28), yaw)
            center = np.r_[xy - .013 * forward, z]
            self.disk("Lamp bezel", center, across, diameter * .51, (18, 20, 23), sort_origin=center)
            self.disk("Signal lens", center - np.r_[forward * .001, 0.], across,
                      diameter * .43, LENS["red"], i % 2, sort_origin=center)

    def phase(self, seconds):
        if not self.light:
            return "green"
        phases = self.scenario.get("signal_phases", self.config["signal"]["phases"])
        offset = self.scenario["signal_offset_s"]
        tick = (seconds + offset) % sum(duration for _, duration in phases)
        for color, duration in phases:
            if tick < duration:
                return color
            tick -= duration
        return phases[-1][0]

    def collision(self, corners):
        low, high = corners.min(axis=0), corners.max(axis=0)
        corners = corners.astype(np.float32)
        for solid in self.solids:
            if np.any(solid.min(axis=0) > high) or np.any(solid.max(axis=0) < low):
                continue
            if cv2.intersectConvexConvex(corners, solid)[0] > 1e-8:
                return True
        return False


def sign_symbol(kind):
    # Approximate the printed discs in JetRacer 5 frames 7, 112, 160 and 398.
    # Coordinates are in disc radii, positive z up. The shaft reaches the rim.
    bar = [(-.77,-.135), (.77,-.135), (.77,.135), (-.77,.135)]
    stem = [(-.10,-.94), (.10,-.94), (.10,.52), (-.10,.52)]
    tip = [(-.23,.48), (.23,.48), (0,.87)]
    if kind == "no_entry":
        return [bar]
    if kind == "straight":
        return [stem, tip]
    sign = TURNS[kind]
    # Rounded elbow. Bound the lower outside corner to the blue face.
    bend = [(-.55,-.76), (-.34,-.87), (-.34,.36), (-.32,.41), (-.27,.43),
            (.22,.43), (.22,.64), (-.27,.64), (-.38,.62), (-.47,.56),
            (-.53,.47), (-.55,.36)]
    arrow = [(.18,.30), (.18,.77), (.59,.535)]
    return [[(sign * x, z) for x, z in polygon] for polygon in (bend, arrow)]


def scaled(color, factor):
    return tuple(min(255, round(channel * factor)) for channel in color)

