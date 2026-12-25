"""Camera 5 view on another car, checked on two rendered cameras with known differences."""
import importlib.util
import json
import math
from pathlib import Path
import sys
import zipfile

import cv2
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from runtime import jet5_camera as cam  # noqa: E402

pytest.importorskip("scipy")


def tool(name):
    spec = importlib.util.spec_from_file_location(name, str(ROOT/"tools"/(name+".py")))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


fitter, builder = tool("fit_jet5_camera"), tool("build_jet5_camera")
SIZE, WALL, HEIGHT = (640, 360), 2.6, .105
LENS5 = (408., .035, 322., 226.)            # Not the values the fit starts from.
PITCH5 = math.radians(7.2)


def textures():
    rng = np.random.RandomState(4)
    floor = np.full((1200, 1600, 3), 45, np.uint8)      # 4 mm per pixel
    floor = cv2.add(floor, cv2.resize(rng.randint(0, 22, (300, 400, 3), np.uint8), (1600, 1200)))
    for x in (650, 950):
        cv2.line(floor, (x, 0), (x, 1200), (235, 238, 236), 13)
    for z in range(0, 1200, 60):
        cv2.line(floor, (800, z), (800, z+25), (40, 200, 235), 8)
    for x in range(660, 950, 36):
        cv2.rectangle(floor, (x, 980), (x+14, 1010), (236, 236, 236), -1)
    for x, z in ((520, 1040), (1080, 1060), (560, 900), (1050, 880)):
        cv2.rectangle(floor, (x-50, z-24), (x+50, z+24), (232, 235, 235), 9)
    wall = np.full((700, 2400, 3), 196, np.uint8)
    for _ in range(170):
        x, y = rng.randint(0, 2300), rng.randint(0, 640)
        cv2.rectangle(wall, (x, y), (x+rng.randint(12, 130), y+rng.randint(12, 90)),
                      tuple(int(c) for c in rng.randint(30, 225, 3)), -1)
    return floor, cv2.GaussianBlur(wall, (0, 0), 1.2)


FLOOR, SCENE = textures()


def camera(lens, pitch, height, extra=(0, 0, 0)):
    """extra: turn of this camera against camera 5, as in the fitted file."""
    level = np.array([[1, 0, 0], [0, math.cos(pitch), math.sin(pitch)], [0, -math.sin(pitch), math.cos(pitch)]])
    turn = cv2.Rodrigues(np.asarray(extra, float))[0]
    return {"lens": lens, "to_world": level.dot(turn.T),
            "height": height}


def hits(c, pixels):
    """World point (right, down from the lens of a level camera, ahead) seen by every pixel."""
    ray = cam.unproject(pixels, c["lens"]).dot(c["to_world"].T)
    floor = np.where(ray[..., 1] > 1e-6, c["height"]/np.maximum(ray[..., 1], 1e-6), np.inf)
    wall = np.where(ray[..., 2] > 1e-6, WALL/np.maximum(ray[..., 2], 1e-6), np.inf)
    on_floor = floor < wall
    p = ray*np.minimum(np.minimum(floor, wall), 50.)[..., None]
    p[..., 1] -= c["height"]                # 0 on the floor, negative above.
    return p, on_floor


def render(c, gain=(1, 1, 1), edge=(0, 0, 0), noise=0):
    grid = np.stack(np.meshgrid(np.arange(1280), np.arange(720)), -1)/2.-.25
    p, on_floor = hits(c, grid)
    f = cv2.remap(FLOOR, (800+p[..., 0]*250).astype(np.float32), (1200-p[..., 2]*250).astype(np.float32),
                  cv2.INTER_LINEAR, borderValue=(60, 60, 60))
    w = cv2.remap(SCENE, (1200+p[..., 0]*250).astype(np.float32), (690+p[..., 1]*250).astype(np.float32),
                  cv2.INTER_LINEAR, borderValue=(180, 180, 180))
    image = cv2.resize(np.where(on_floor[..., None], f, w).astype(np.uint8), SIZE, interpolation=cv2.INTER_AREA)
    image = image*cam.gain_map({"log_gain": np.log(gain), "log_edge": edge}, SIZE)
    return np.clip(image+np.random.RandomState(noise).normal(0, 1.5, image.shape), 0, 255).astype(np.uint8)


def true_pixels(c5, c, pixels):
    p, on_floor = hits(c5, pixels)
    p = p+(0, c["height"], 0)
    return cam.project(p.dot(c["to_world"]), c["lens"]), on_floor


def fitted_pixels(car, pixels):
    down = np.array([0, math.cos(car["pitch_rad"]), math.sin(car["pitch_rad"])])
    lens, (dx, dy) = car["lens"], car["center_shift_px"]
    rays = cam.move(cam.unproject(pixels, lens), car["rotation_rad"], car["height_ratio"]*down, car["pitch_rad"])
    return cam.project(rays, (lens[0], lens[1], lens[2]+dx, lens[3]+dy))


JET5 = camera(LENS5, PITCH5, HEIGHT)
CASES = {
    "tilt": dict(extra=np.radians([4., 0., 0.]), height=HEIGHT, center=(0, 0)),
    "all": dict(extra=np.radians([-3., 3.5, 2.]), height=HEIGHT+.012, center=(-6, 5)),
    "low": dict(extra=np.radians([3., -5., -2.5]), height=HEIGHT-.012, center=(5, -4)),
}


@pytest.fixture(scope="module", params=sorted(CASES))
def pair(request):
    case = CASES[request.param]
    lens = LENS5[:2]+(LENS5[2]+case["center"][0], LENS5[3]+case["center"][1])
    other = camera(lens, PITCH5, case["height"], case["extra"])
    ref = render(JET5, noise=1)
    new = render(other, gain=(.86, 1.02, 1.14), edge=(.14, -.04, -.10), noise=2)
    return case, other, ref, new, fitter.fit(ref, new)


def test_lens_model_inverts_over_the_whole_picture():
    grid = np.stack(np.meshgrid(np.arange(0, 640, 7), np.arange(0, 360, 7)), -1)
    assert np.abs(cam.project(cam.unproject(grid, fitter.LENS), fitter.LENS)-grid).max() < 1e-6


def test_view_lands_where_camera_5_sees_it(pair):
    case, other, _, _, car = pair
    grid = np.stack(np.meshgrid(np.arange(20, 640, 20), np.arange(20, 360, 20)), -1).reshape(-1, 2)
    want, on_floor = true_pixels(JET5, other, grid)
    seen = (want > 0).all(1) & (want < SIZE).all(1)
    error = np.hypot(*(fitted_pixels(car, grid)-want).T)
    before = np.hypot(*(grid-want).T)
    print(case, "floor", np.median(before[seen & on_floor]), "->", np.percentile(error[seen & on_floor], [50, 95]),
          "room", np.percentile(error[seen & ~on_floor], [50, 95]), car["fit"])
    assert np.percentile(error[seen & on_floor], 95) < 2.5
    assert np.percentile(error[seen & ~on_floor], 95) < 2.5
    assert abs(car["fit"]["height_cm"]-(case["height"]-HEIGHT)*100) < .5


def test_colour_comes_back(pair):
    _, _, ref, new, car = pair
    view = cam.View(car, SIZE)

    def gap(image):
        small = [cv2.resize(cv2.GaussianBlur(i, (0, 0), 6), (40, 22)).astype(float) for i in (ref, image)]
        return np.abs(small[0]-small[1]).mean()
    assert gap(view(new)) < .35*gap(view.warp(new))


def test_wrong_scene_is_refused():
    with pytest.raises(ValueError):
        fitter.fit(render(JET5), np.random.RandomState(0).randint(0, 255, (360, 640, 3), np.uint8))


def car_entry(**change):
    return dict({"rotation_rad": [.05, 0, 0], "height_ratio": 0., "pitch_rad": .15, "lens": list(fitter.LENS),
                 "center_shift_px": [0, 0], "color": {"log_gain": [0.]*3, "log_edge": [0.]*3}}, **change)


def config():
    return {"schema": 1, "source": {"serial": "FIVE", "hostname": "jetracer-5", "size": [640, 360],
                                    "pipeline": "pipeline-of-5 ! appsink"}, "cars": {"OTHER": car_entry()}}


class JetCam:
    def __init__(self, **kwargs):
        self.frame = np.random.RandomState(3).randint(0, 255, (360, 640, 3), np.uint8)
        self.opened = self._gst_str()

    def _gst_str(self):
        return "own ! appsink"

    def _read(self):
        return self.frame


def test_no_difference_leaves_the_picture_alone():
    frame = JetCam().frame
    assert np.array_equal(cam.View(car_entry(rotation_rad=[0, 0, 0]), SIZE)(frame), frame)


def test_only_the_other_car_is_changed():
    assert cam.make_camera_class(JetCam, config(), "FIVE") is JetCam
    own = JetCam._read, JetCam._gst_str
    camera = cam.make_camera_class(JetCam, config(), "OTHER")(width=640, height=360)
    assert camera.opened == "pipeline-of-5 ! appsink"
    assert not np.array_equal(camera._read(), camera.frame)
    assert (JetCam._read, JetCam._gst_str) == own and JetCam().opened == "own ! appsink"
    with pytest.raises(RuntimeError, match="chưa căn"):
        cam.make_camera_class(JetCam, config(), "UNKNOWN")


def test_never_runs_uncorrected_in_silence():
    with pytest.raises(RuntimeError, match="_read"):
        cam.make_camera_class(type("Odd", (), {"_gst_str": lambda self: ""}), config(), "OTHER")
    with pytest.raises(RuntimeError, match="640x360"):
        cam.make_camera_class(JetCam, config(), "OTHER")(width=224, height=224)
    with pytest.raises(RuntimeError, match="Thiếu"):
        cam.load_config(ROOT/"khong-co.json")


@pytest.mark.parametrize("version", ["11", "12"])
def test_package_changes_one_import_and_the_label(tmp_path, version):
    package = ROOT/".local"/"live-inference-jet5-signs{}.zip".format(version)
    if not package.is_file():
        pytest.skip("no package")
    (tmp_path/"runtime").mkdir()
    (tmp_path/"runtime/jet5_camera.py").write_bytes((ROOT/"runtime/jet5_camera.py").read_bytes())
    (tmp_path/"runtime/jet5_camera.json").write_text(json.dumps(config()), encoding="utf-8")
    out = tmp_path/"out.zip"
    builder.build(package, out, tmp_path)
    with zipfile.ZipFile(str(package)) as a, zipfile.ZipFile(str(out)) as b:
        assert set(b.namelist())-set(a.namelist()) == set(builder.ADDED)
        old, new = (["".join(c["source"]) for c in json.loads(z.read("live_inference.ipynb"))["cells"]] for z in (a, b))
    back = [s.replace(builder.CAMERA, builder.IMPORT).replace("_CAM5", "") for s in new]
    assert back == old and sum(s.count(builder.CAMERA) for s in new) == 1
