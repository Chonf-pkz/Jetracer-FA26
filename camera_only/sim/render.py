"""Headless perspective camera with a metric ground plane and opaque 3D meshes."""

from pathlib import Path
import math

import cv2
import numpy as np

from .scene import direction


def camera_axes(yaw, pitch, roll):
    horizontal = np.r_[direction(yaw), 0.]
    right = np.r_[direction(yaw + math.pi / 2), 0.]
    up = np.array([0., 0., 1.])
    forward = math.cos(pitch) * horizontal - math.sin(pitch) * up
    down = -math.sin(pitch) * horizontal - math.cos(pitch) * up
    return np.column_stack((math.cos(roll) * right + math.sin(roll) * down,
                            -math.sin(roll) * right + math.cos(roll) * down, forward))


class Camera:
    def __init__(self, layout, settings, scene, texture=None):
        self.layout = layout
        self.scene = scene
        self.settings = settings
        self.width, self.height = settings["width"], settings["height"]
        self.near = .018
        if settings["intrinsics_normalized"] is None:
            fx = self.width / (2 * math.tan(math.radians(settings["horizontal_fov_deg"]) / 2))
            self.fx = self.fy = fx
            self.cx, self.cy = (self.width - 1) / 2, (self.height - 1) / 2
        else:
            fx, fy, cx, cy = settings["intrinsics_normalized"]
            self.fx, self.fy = fx * self.width, fy * self.height
            self.cx, self.cy = cx * self.width, cy * self.height
        self.distortion_map = None
        if any(settings["distortion"]):
            u, v = np.meshgrid(np.arange(self.width, dtype=np.float32), np.arange(self.height, dtype=np.float32))
            k = np.array([[self.fx, 0, self.cx], [0, self.fy, self.cy], [0, 0, 1.]])
            if settings.get("distortion_clamp_r2"):
                self.distortion_map = undistort_clamped(u, v, k, settings["distortion"],
                                                        settings["distortion_clamp_r2"])
            else:
                pixels = np.stack((u, v), axis=-1).reshape(-1, 1, 2)
                self.distortion_map = cv2.undistortPoints(pixels, k, np.asarray(settings["distortion"]),
                                                          P=k).reshape(self.height, self.width, 2)
            # A barrel lens sees past the pinhole image of the same size. Draw a canvas that covers
            # everything it sees. Without this the rim of the picture was smeared border pixels.
            low = np.floor(self.distortion_map.min(axis=(0, 1))) - 1
            size = np.ceil(self.distortion_map.max(axis=(0, 1))) + 2 - low
            if size.max() > 6 * self.width:
                raise ValueError("Distortion does not fit this picture size; set camera.distortion_clamp_r2")
            self.distortion_map = (self.distortion_map - low).astype(np.float32)
            self.cx, self.cy = self.cx - low[0], self.cy - low[1]
            self.width, self.height = int(size[0]), int(size[1])
        u, v = np.meshgrid(np.arange(self.width, dtype=np.float32), np.arange(self.height, dtype=np.float32))
        self.rays = np.stack(((u - self.cx) / self.fx, (v - self.cy) / self.fy, np.ones_like(u)), axis=-1)
        self.prepare_faces()
        self.texture = material_texture(layout, scene) if texture is None else texture
        self._sky = np.full((self.height, self.width, 3), (171, 174, 182), np.uint8)

    def prepare_faces(self):
        self.faces = tuple(self.scene.faces)
        self.vertices = np.concatenate([face.vertices for face in self.faces])
        self.starts = np.r_[0, np.cumsum([len(face.vertices) for face in self.faces])]
        self.layered = np.array([i for i, face in enumerate(self.faces) if face.sort_origin is not None])
        self.layer_origins = np.array([self.faces[i].sort_origin for i in self.layered])
        self.phase_colors = {phase: [face.rgb(phase) for face in self.faces]
                             for phase in ("red", "dark", "green")}

    def pose(self, xy, yaw):
        cfg = self.settings
        xy = xy + direction(yaw) * cfg["forward_m"] + direction(yaw + math.pi / 2) * cfg["right_m"]
        axes = camera_axes(yaw + math.radians(cfg["yaw_right_deg"]),
                           math.radians(cfg["pitch_down_deg"]), math.radians(cfg["roll_deg"]))
        return np.r_[xy, cfg["height_m"]], axes

    def render(self, xy, yaw, phase):
        eye, axes = self.pose(xy, yaw)
        return self.render_from(eye, axes, phase)

    def ground(self, eye, axes):
        """The mat and the floor. In bands of rows: large temporary arrays cost far more than the arithmetic."""
        return np.concatenate([self.ground_rows(self.rays[row:row + 24], self._sky[row:row + 24], eye, axes)
                               for row in range(0, self.height, 24)])

    def ground_rows(self, rays, sky, eye, axes):
        rays = rays @ axes.T.astype(np.float32)
        downward = rays[:, :, 2] < -1e-4
        if not downward.any():
            return sky
        distance = np.divide(-eye[2], rays[:, :, 2], where=downward, out=np.zeros_like(rays[:, :, 2]))
        xy = (eye[:2] + distance[:, :, None] * rays[:, :, :2]).astype(np.float32)
        scale = self.layout.scale
        image = cv2.remap(self.texture, xy * scale - .5, None, cv2.INTER_LINEAR,
                          borderMode=cv2.BORDER_CONSTANT, borderValue=(166, 161, 151))
        x, y = xy.transpose(2, 0, 1)
        off_board = downward & ((x < 0) | (y < 0) | (x >= self.layout.width) | (y >= self.layout.height))
        joints = ((x % .60 < .007) | (y % .60 < .007)) & off_board
        image[joints] = (137, 131, 121)
        image[~downward] = sky[~downward]
        return image

    def render_from(self, eye, axes, phase):
        image = self.ground(eye, axes)
        transformed = (self.vertices - eye) @ axes
        depth = transformed[:, 2]
        nearest = np.minimum.reduceat(depth, self.starts[:-1])
        farthest = np.maximum.reduceat(depth, self.starts[:-1])
        active = np.flatnonzero(farthest > self.near)
        depth_order = (nearest + farthest) * .5
        if self.layered.size:
            depth_order[self.layered] = (self.layer_origins - eye) @ axes[:, 2]
        order = active[np.argsort(-depth_order[active], kind="stable")]
        colors = self.phase_colors[phase]
        # Lab geometry is composed of opaque flat faces with shallow, non-intersecting details.
        for i in order:
            polygon = transformed[self.starts[i]:self.starts[i + 1]]
            if nearest[i] < self.near:
                polygon = clip_near(polygon, self.near)
            px = self.cx + self.fx * polygon[:, 0] / polygon[:, 2]
            py = self.cy + self.fy * polygon[:, 1] / polygon[:, 2]
            if px.max() < 0 or px.min() >= self.width or py.max() < 0 or py.min() >= self.height:
                continue
            points = np.rint(np.column_stack((px, py)) * 16).astype(np.int32)
            cv2.fillPoly(image, [points], colors[i], cv2.LINE_AA, shift=4)
        if self.scene.lighting != 1.:
            image = cv2.convertScaleAbs(image, alpha=self.scene.lighting)
        if self.distortion_map is not None:
            image = cv2.remap(image, self.distortion_map, None, cv2.INTER_LINEAR,
                              borderMode=cv2.BORDER_REPLICATE)
        return image


def undistort_clamped(u, v, k, distortion, clamp):
    """Inverse of r_image = r * (1 + k1 * min(clamp, r^2)), the lens model fitted in runtime/jet5_v12.json."""
    x, y = (u - k[0, 2]) / k[0, 0], (v - k[1, 2]) / k[1, 1]
    r = np.linspace(0., 4., 8001)
    seen = np.maximum.accumulate(r * (1. + distortion[0] * np.minimum(clamp, r * r)))
    radius = np.hypot(x, y)
    scale = np.interp(radius, seen, r) / np.maximum(radius, 1e-9)
    return np.stack((k[0, 2] + k[0, 0] * x * scale, k[1, 2] + k[1, 1] * y * scale), axis=-1)


def clip_near(vertices, near):
    result = []
    a = vertices[-1]
    for b in vertices:
        if (a[2] >= near) != (b[2] >= near):
            result.append(a + (b - a) * ((near - a[2]) / (b[2] - a[2])))
        if b[2] >= near:
            result.append(b)
        a = b
    return np.asarray(result)


def material_texture(layout, scene):
    raw = layout.texture
    show_yellow = scene.scenario.get("show_yellow", scene.scenario.get("lane_mode") != "one_way"
                                     or scene.junction is not None)
    if not show_yellow:
        raw = raw.copy()
        raw[layout.yellow] = (0, 0, 0)
    black, white = scene.config.get("print_levels", ([32, 35, 36], [233.45, 236.45, 237.45]))
    black, white = np.array(black, np.float32), np.array(white, np.float32)
    color = raw.astype(np.float32) * ((white - black) / 255.) + black
    y, x = np.ogrid[:raw.shape[0], :raw.shape[1]]
    x = x.astype(np.float32) / layout.scale
    y = y.astype(np.float32) / layout.scale
    # Repeatable highlights on the black printed sheet. Glare patches are in world meters.
    wrinkles = np.maximum(0., np.sin(49*x + 13*y + 2*np.sin(21*y)) * np.sin(15*x - 39*y)) ** 6
    color += (wrinkles * 13)[:, :, None]
    for cx, cy, rx, ry, strength in scene.glare:
        influence = np.exp(-2.0 * (((x-cx) / rx)**2 + ((y-cy) / ry)**2)) * strength
        color += (245 - color) * influence[:, :, None]
    return np.clip(color, 0, 255).astype(np.uint8)


def save_rgb(filename, image):
    filename = Path(filename)
    filename.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(filename), cv2.cvtColor(image, cv2.COLOR_RGB2BGR)):
        raise OSError(f"Cannot write {filename}")

