"""Compare one still of jetracer-5 with one of another car; write runtime/jet5_camera.json.

    python tools/fit_jet5_camera.py cam_xe5 cam_xemoi

Both cars must have stood on the same spot, before the same scene. Laptop only.
Also writes <new folder>/so-sanh.png: camera 5, the new car raw, the new car
corrected, and the remaining difference.
"""
import argparse
import json
import math
from pathlib import Path
import sys

import cv2
import numpy as np
from scipy.optimize import least_squares

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from runtime.jet5_camera import CONFIG, SCHEMA, View, gain_map, move, project, unproject  # noqa: E402

# The V12 floor lens (focal 398.9, k1 -0.249, row 234.4, horizon 163) rewritten
# for the whole picture: its polynomial folds back in the upper corners.
LENS = (398.9, .02, 320., 234.4)
PITCH = .150
HEIGHT_M = .102
GOOD_PX = 2.


def match(ref, new):
    sift = cv2.SIFT_create(6000, contrastThreshold=.015)
    light = cv2.createCLAHE(3., (8, 5))
    found = [sift.detectAndCompute(light.apply(cv2.cvtColor(i, cv2.COLOR_BGR2GRAY)), None) for i in (ref, new)]
    if min(len(k) for k, _ in found) < 50:
        raise ValueError("Ảnh quá ít chi tiết")
    pairs = cv2.BFMatcher().knnMatch(found[0][1], found[1][1], k=2)
    keep = [p[0] for p in pairs if len(p) == 2 and p[0].distance < .75*p[1].distance]
    ends = np.array([found[0][0][m.queryIdx].pt+found[1][0][m.trainIdx].pt for m in keep]).reshape(-1, 4)
    ends = np.unique(np.round(ends, 1), axis=0)
    return ends[:, :2], ends[:, 2:]


def kabsch(a, b):
    u, _, vt = np.linalg.svd(b.T.dot(a))
    return u.dot(np.diag([1., 1., np.linalg.det(u.dot(vt))])).dot(vt)


def rough(a, b):
    """Rotation most ray pairs agree on; height moves near floor points a few degrees."""
    rng, best = np.random.RandomState(1), None
    for _ in range(1500):
        i = rng.choice(len(a), 2, replace=False)
        good = np.sum(a.dot(kabsch(a[i], b[i]).T)*b, 1) > math.cos(math.radians(1.5))
        if best is None or good.sum() > best.sum():
            best = good
    r = kabsch(a[best], b[best])
    return cv2.Rodrigues(r)[0].ravel(), np.sum(a.dot(r.T)*b, 1) > math.cos(math.radians(8.))


def fit_view(p, q):
    """p: pixels of camera 5, q: the same things in the new picture."""
    if len(p) < 40:
        raise ValueError("Chỉ khớp được {} điểm giữa hai ảnh".format(len(p)))
    start, near = rough(unproject(p, LENS), unproject(q, LENS))
    p, q = p[near], q[near]

    # rotation, shift/height, pitch of camera 5, focal and curve (same lens
    # type, shared), optical centre of the new camera.
    guess = np.r_[start, 0., 0., 0., PITCH, LENS[0], LENS[1], 0., 0.]
    prior = np.r_[0., 0., 0., 0., 0., 0., PITCH, LENS[0], LENS[1], 0., 0.]
    sigma = np.r_[[.3]*3, [.3]*3, .026, 15., .03, 8., 8.]

    def error(v):
        lens = (v[7], v[8])+LENS[2:]
        rays = move(unproject(p, lens), v[:3], v[3:6], v[6])
        return project(rays, (v[7], v[8], LENS[2]+v[9], LENS[3]+v[10]))-q

    def cost(v):
        e = np.hypot(*error(v).T)
        return np.r_[np.sqrt(2.25*np.log1p((e/1.5)**2)), (v-prior)/sigma]

    v = least_squares(cost, guess, x_scale=sigma).x
    e = np.hypot(*error(v).T)
    good = e < GOOD_PX
    # Evidence has to come from the road as well as from the room.
    low = good & (p[:, 1] > 215)
    if good.sum() < 40 or low.sum() < 12 or np.ptp(p[good, 0]) < 320:
        raise ValueError("Khớp chưa đủ chắc: {} điểm, {} điểm trên mặt đường".format(good.sum(), low.sum()))
    down = np.array([0., math.cos(v[6]), math.sin(v[6])])
    shift = v[3:6]*HEIGHT_M
    ahead = np.array([0., -math.sin(v[6]), math.cos(v[6])])
    car = {"rotation_rad": v[:3].tolist(), "height_ratio": float(v[3:6].dot(down)), "pitch_rad": float(v[6]),
           "lens": [v[7], v[8], LENS[2], LENS[3]], "center_shift_px": v[9:11].tolist()}
    report = {"points": int(good.sum()), "road_points": int(low.sum()), "median_px": float(np.median(e[good])),
              "rotation_deg": np.degrees(v[:3]).tolist(), "height_cm": float(shift.dot(down)*100),
              "place_right_cm": float(-shift[0]*100), "place_ahead_cm": float(-shift.dot(ahead)*100)}
    return car, report


def fit_color(ref, warped, inside):
    """Per channel log gain, constant plus a share growing with radius squared."""
    h, w = ref.shape[:2]
    small = (w//8, h//8)
    a, b = (cv2.resize(cv2.GaussianBlur(i, (0, 0), 4), small, interpolation=cv2.INTER_AREA).astype(np.float64)
            for i in (ref, warped))
    usable = cv2.resize(inside.astype(np.uint8), small, interpolation=cv2.INTER_AREA) > 0
    for i in (a, b):
        usable &= (i.min(-1) > 20) & (i.max(-1) < 238)
    if usable.sum() < 400:
        raise ValueError("Ảnh quá cháy hoặc quá tối để so màu")
    x, y = np.meshgrid((np.arange(small[0])+.5)*8, (np.arange(small[1])+.5)*8)
    r2 = ((x-w/2.)**2+(y-h/2.)**2)/((w/2.)**2+(h/2.)**2)
    basis = np.stack((np.ones(usable.sum()), r2[usable]), 1)
    level, edge = [], []
    for c in range(3):
        want = np.log(a[..., c][usable]/b[..., c][usable])
        weight = np.ones(len(want))
        for _ in range(12):                 # People and reflections move between stills.
            s = np.sqrt(weight)
            v = np.linalg.lstsq(basis*s[:, None], want*s, rcond=None)[0]
            weight = 1./(1.+((want-basis.dot(v))/.06)**2)
        level.append(float(v[0]))
        edge.append(float(v[1]))
    return {"log_gain": level, "log_edge": edge}


def fit(ref, new):
    size = (ref.shape[1], ref.shape[0])
    if new.shape != ref.shape:
        raise ValueError("Hai ảnh khác cỡ")
    car, report = fit_view(*match(ref, new))
    car["color"] = {"log_gain": [0.]*3, "log_edge": [0.]*3}
    view = View(car, size)
    warped = view.warp(new)
    car["color"] = fit_color(ref, warped, view.inside)
    gain = gain_map(car["color"], size)
    report["gain_bgr_center"] = gain[size[1]//2, size[0]//2].tolist()
    report["gain_bgr_corner"] = gain[0, 0].tolist()
    report["missing_percent"] = float(100.*(1.-view.inside.mean()))
    car["fit"] = report
    return car


def warnings(report):
    out = []
    if max(abs(report["place_right_cm"]), abs(report["place_ahead_cm"])) > 2.:
        out.append("Hai ảnh chụp lệch chỗ {:+.1f} cm ngang, {:+.1f} cm dọc. Đặt lại xe đúng vạch rồi chụp lại; "
                   "nếu lần nào cũng vậy thì giá camera xe này lắp khác chỗ.".format(
                       report["place_right_cm"], report["place_ahead_cm"]))
    if report["missing_percent"] > 4.:
        out.append("Camera xe này không nhìn thấy {:.0f}% khung hình của xe 5; phần đó chỉ là ảnh kéo dài.".format(
            report["missing_percent"]))
    if abs(report["height_cm"]) > 2.:
        out.append("Camera cao khác xe 5 {:+.1f} cm: mặt đường đúng, biển báo gần xe còn lệch vài pixel.".format(
            report["height_cm"]))
    if report["median_px"] > 1.:
        out.append("Sai số còn {:.1f} px, hơi lớn.".format(report["median_px"]))
    return out


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("jet5", type=Path)
    parser.add_argument("other", type=Path)
    parser.add_argument("--out", type=Path, default=CONFIG)
    args = parser.parse_args()
    metas = [json.loads((d/"meta.json").read_text(encoding="utf-8")) for d in (args.jet5, args.other)]
    ref, new = (cv2.imdecode(np.fromfile(str(d/"frame.png"), np.uint8), 1) for d in (args.jet5, args.other))
    if metas[0]["serial"] == metas[1]["serial"]:
        sys.exit("Hai ảnh cùng một xe (seri trùng nhau)")
    if metas[0]["pipeline"] != metas[1]["pipeline"]:
        sys.exit("Ảnh xe mới chưa chụp bằng pipeline của xe 5. Chụp lại với --like.")
    if metas[1]["own_pipeline"] != metas[0]["own_pipeline"]:
        print("jetcam hai xe KHÁC nhau:\n  xe 5  :", metas[0]["own_pipeline"], "\n  xe mới:", metas[1]["own_pipeline"])
    if metas[1]["isp_files"] != metas[0]["isp_files"]:
        print("File ISP hai xe KHÁC nhau; phần màu được bù trong code.")
    config = {"schema": SCHEMA, "source": {k: metas[0][k] for k in ("serial", "hostname", "pipeline", "size")},
              "cars": {}}
    if args.out.exists():
        old = json.loads(args.out.read_text(encoding="utf-8"))
        if old["source"] != config["source"]:
            sys.exit("{} thuộc một ảnh chuẩn khác. Chuyển file đó đi trước.".format(args.out))
        config = old
    try:
        car = fit(ref, new)
    except ValueError as error:
        sys.exit("CHƯA CĂN ĐƯỢC: {}. Chụp lại ở chỗ nhiều vạch và đồ vật, hai xe cùng vị trí.".format(error))
    car["hostname"] = metas[1]["hostname"]
    r = car["fit"]
    print("Khớp {points} điểm ({road_points} trên mặt đường), sai số giữa {median_px:.2f} px".format(**r))
    print("Lệch góc x/y/z: {:+.1f} / {:+.1f} / {:+.1f} độ; cao hơn xe 5 {:+.1f} cm".format(
        *(r["rotation_deg"]+[r["height_cm"]])))
    print("Bù màu B/G/R: giữa", np.round(r["gain_bgr_center"], 2), "góc", np.round(r["gain_bgr_corner"], 2))
    for line in warnings(r):
        print("CẢNH BÁO:", line)

    fixed = View(car, (ref.shape[1], ref.shape[0]))(new)
    sheet = np.vstack((np.hstack((ref, new)), np.hstack((fixed, cv2.absdiff(ref, fixed)))))
    for text, at in (("XE 5", (8, 24)), ("XE MOI - GOC", (648, 24)), ("XE MOI - DA NAN", (8, 384)),
                     ("CHENH LECH", (648, 384))):
        cv2.putText(sheet, text, at, cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(sheet, text, at, cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 255, 255), 2, cv2.LINE_AA)
    cv2.imencode(".png", sheet)[1].tofile(str(args.other/"so-sanh.png"))
    config["cars"][metas[1]["serial"]] = car
    args.out.write_text(json.dumps(config, ensure_ascii=False, indent=1)+"\n", encoding="utf-8", newline="\n")
    print("Đã ghi", args.out, "và", args.other/"so-sanh.png")


if __name__ == "__main__":
    main()
