"""Export the current scenario as a self-contained glTF 2.0 binary scene."""

from collections import defaultdict
import math
from pathlib import Path

import numpy as np
from PIL import Image
import trimesh
from trimesh.visual.material import PBRMaterial

from .render import Camera, camera_axes, save_rgb
from .scene import direction, scaled

# World uses SVG axes with Z up. glTF uses Y up and its camera looks along -Z.
GLTF_AXES = np.array([[1., 0., 0.], [0., 0., 1.], [0., -1., 0.]])


def add_car(env):
    car = env.vehicle
    yaw = env.yaw
    xy, forward = env.xy, direction(yaw)
    right = direction(yaw + math.pi / 2)
    length = car["front_m"] + car["rear_m"]
    center = xy + (car["front_m"] - car["rear_m"]) / 2 * forward
    env.scene.box("JetRacer chassis", (*center, .055), (length, car["width_m"] * .67, .036),
                  (25, 34, 40), yaw)
    env.scene.box("Jetson Nano board", (*(center - .035 * forward), .085), (.09, .08, .02),
                  (40, 88, 57), yaw)
    eye, _ = env.camera.pose(xy, yaw)
    env.scene.box("Camera mount", (*eye[:2], eye[2] / 2), (.014, .036, eye[2]), (35, 46, 54), yaw)
    for along in (0., car["wheelbase_m"]):
        for side in (-1, 1):
            wheel = xy + along * forward + side * right * (car["width_m"] / 2 - .012)
            env.scene.box("JetRacer tire", (*wheel, .031), (.062, .024, .062), (27, 28, 31), yaw)
            env.scene.box("Blue wheel hub", (*(wheel + side * right * .012), .031), (.035, .004, .035),
                          (24, 95, 170), yaw)


def plane(name, vertices, color, scene, texture=None):
    mesh = trimesh.Trimesh(vertices=np.asarray(vertices) @ GLTF_AXES.T,
                           faces=[[0, 1, 2], [0, 2, 3]], process=False)
    material = PBRMaterial(name=name, baseColorFactor=[*color, 255], baseColorTexture=texture,
                           metallicFactor=0., roughnessFactor=.83, doubleSided=True)
    mesh.visual = trimesh.visual.TextureVisuals(uv=[[0, 1], [1, 1], [1, 0], [0, 0]], material=material)
    scene.add_geometry(mesh, node_name=name)


def export_scene(env, filename, preview=None):
    if preview:
        save_rgb(Path(preview) / "onboard.png", env.render())
    add_car(env)
    camera = env.camera
    scene = trimesh.Scene()
    w, h = env.layout.width, env.layout.height
    plane("Lab floor", [(-2.45,-2.45,-.003), (w+2.45,-2.45,-.003),
                         (w+2.45,h+2.45,-.003), (-2.45,h+2.45,-.003)], (169, 163, 153), scene)
    plane("Smart City 7 x 3 m SVG print", [(0,0,0), (w,0,0), (w,h,0), (0,h,0)], (255,255,255),
          scene, Image.fromarray(camera.texture))
    meshes = defaultdict(list)
    for face in env.scene.faces:
        meshes[(face.name, face.rgb(env.light))].append(face.vertices)
    for (name, color), polygons in meshes.items():
        vertices, faces = [], []
        for poly in polygons:
            start = len(vertices)
            vertices.extend(poly)
            faces.extend((start, start + i, start + i + 1) for i in range(1, len(poly) - 1))
        mesh = trimesh.Trimesh(vertices=np.asarray(vertices) @ GLTF_AXES.T, faces=faces, process=False)
        mesh.visual = trimesh.visual.TextureVisuals(material=PBRMaterial(
            name=name, baseColorFactor=[*scaled(color, env.scene.lighting), 255],
            metallicFactor=0., roughnessFactor=.7, doubleSided=True))
        scene.add_geometry(mesh, geom_name=name, node_name=name)
    eye, axes = camera.pose(env.xy, env.yaw)
    scene.camera = trimesh.scene.Camera(name="JetRacer onboard", resolution=[camera.width, camera.height],
                                        focal=[camera.fx, camera.fy], z_near=.018, z_far=25)
    pose = np.eye(4)
    pose[:3, :3] = GLTF_AXES @ axes @ np.diag([1., -1., -1.])
    pose[:3, 3] = GLTF_AXES @ eye
    scene.camera_transform = pose
    filename = Path(filename)
    filename.parent.mkdir(parents=True, exist_ok=True)
    scene.export(filename)
    if preview:
        settings = {**env.cfg["camera"], "width": 1200, "height": 720, "horizontal_fov_deg": 79.,
                    "intrinsics_normalized": None, "distortion": [0, 0, 0, 0, 0]}
        overview = Camera(env.layout, settings, env.scene)
        eye = np.array([w * .58, h + 2.08, 4.3])
        aim = np.array([w / 2, h / 2, 0.]) - eye
        axes = camera_axes(math.atan2(aim[1], aim[0]), math.atan2(-aim[2], np.linalg.norm(aim[:2])), 0.)
        save_rgb(Path(preview) / "overview.png", overview.render_from(eye, axes, env.light))

