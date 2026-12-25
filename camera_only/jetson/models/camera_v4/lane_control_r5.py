"""Local camera-only lane tracking and junction decisions for the test table."""

from collections import namedtuple
from itertools import combinations
from camera_motor import COMMAND_TIMEOUT_S, R5_SPEED_LIMIT
from turn_guard_r5 import TurnGuard, side_stripes, transverse
import math

import cv2
import numpy as np


Decision = namedtuple("Decision", "speed steering branch status path clearance")
DIRECTIONS = {-1: "left", 0: "straight", 1: "right"}
ARROWS = {"turn_left_only": -1, "straight_only": 0, "turn_right_only": 1}
TEST_SPEED = .15
TURN_SPEED = .12
ONE_EDGE_SPEED = .08
# The short turn still needs an image-supported, collision-checked forward prefix.
SHORT_TURN_M = .24


def _stop(status, branch=None):
    return Decision(0., 0., branch, status, [], 0.)


class GroundView:
    """Project the floor to a local grid with x right and y forward of the rear axle."""

    SCALE = 100
    ORIGIN = (110, 148)
    SIZE = (221, 149)

    def __init__(self, config):
        self.calibration_frame = tuple(config.get("frame_size", [640, 480]))
        self.intrinsics = config.get("camera_intrinsics")
        self.maps = {}
        if self.intrinsics is not None:
            self.matrix = np.asarray(self.intrinsics["K"], dtype=np.float64).reshape(3, 3)
            self.distortion = np.asarray(self.intrinsics["D"], dtype=np.float64)
            if (self.intrinsics["model"] != "plumb_bob" or self.distortion.size != 5
                    or not np.isfinite(self.matrix).all() or not np.isfinite(self.distortion).all()
                    or min(self.matrix[0, 0], self.matrix[1, 1]) <= 0):
                raise ValueError("Cần thông số CameraInfo pinhole plumb_bob hợp lệ.")
        image = np.asarray(config["image_points"], dtype=np.float32)
        ground = np.asarray(config["ground_points_m"], dtype=np.float32)
        if (image.shape != (4, 2) or ground.shape != image.shape
                or not np.isfinite(image).all() or not np.isfinite(ground).all()
                or not ((0 <= image) & (image <= 1)).all()
                or not cv2.isContourConvex(image)):
            raise ValueError("Cần bốn mốc mặt sàn theo thứ tự trái gần, phải gần, phải xa, trái xa.")
        self.ground = cv2.getPerspectiveTransform(self.rectify_points(image), ground)
        self.image = np.linalg.inv(self.ground)
        self.grid = np.asarray([[self.SCALE, 0., self.ORIGIN[0]],
                                [0., -self.SCALE, self.ORIGIN[1]],
                                [0., 0., 1.]])
        self.warp = self.grid @ self.ground
        self.near = float(ground[:2, 1].mean())
        self.width = float(config["lane_width_m"])
        self.wheelbase = float(config["wheelbase_m"])
        self.half_width = float(config["vehicle_width_m"]) / 2.
        self.max_steer = float(config["max_steer"])
        if not (.38 <= self.width <= .90 and .12 <= self.wheelbase <= .24
                and .075 <= self.half_width <= .14 and .25 <= self.max_steer <= .45
                and .20 <= self.near <= .50):
            raise ValueError("Kích thước xe hoặc làn không hợp lệ.")

    def rectify_points(self, uv):
        uv = np.asarray(uv, dtype=np.float32).reshape(-1, 2)
        if self.intrinsics is None:
            return uv
        resolution = np.asarray(self.calibration_frame, dtype=np.float32)
        pixels = (uv * resolution).reshape(-1, 1, 2)
        return cv2.undistortPoints(pixels, self.matrix, self.distortion, P=self.matrix)[:, 0] / resolution

    def pixel(self, points, shape):
        points = np.asarray(points, dtype=np.float32).reshape(1, -1, 2)
        rectified = cv2.perspectiveTransform(points, self.image)[0]
        if self.intrinsics is None:
            return rectified * [shape[1], shape[0]]
        rays = np.column_stack((rectified * self.calibration_frame, np.ones(len(rectified)))) @ np.linalg.inv(self.matrix).T
        raw, _ = cv2.projectPoints(rays, np.zeros(3), np.zeros(3), self.matrix, self.distortion)
        return (raw[:, 0] / self.calibration_frame) * [shape[1], shape[0]]

    def project(self, uv):
        uv = self.rectify_points(uv).reshape(1, -1, 2)
        return cv2.perspectiveTransform(uv, self.ground)[0]

    def raster(self, mask):
        height, width = mask.shape
        if self.intrinsics is not None:
            size = (width, height)
            if size not in self.maps:
                scale = np.diag([width/self.calibration_frame[0], height/self.calibration_frame[1], 1.])
                matrix = scale @ self.matrix
                self.maps[size] = cv2.initUndistortRectifyMap(
                    matrix, self.distortion, None, matrix, size, cv2.CV_32FC1)
            mask = cv2.remap(mask, *self.maps[size], interpolation=cv2.INTER_NEAREST)
        transform = self.warp @ np.diag([1. / width, 1. / height, 1.])
        return cv2.warpPerspective(mask, transform, self.SIZE, flags=cv2.INTER_NEAREST)

    def indices(self, x, y):
        return (np.clip(np.rint(self.ORIGIN[1] - y * self.SCALE).astype(int), 0, self.SIZE[1] - 1),
                np.clip(np.rint(self.ORIGIN[0] + x * self.SCALE).astype(int), 0, self.SIZE[0] - 1))


def _reject_floor_glare(ids, stats, valid, near_model, blue, green, red,
                         saturation, difference, diagnostics, previous=False, cast_filter=False, floor_filter=False):
    """Drop isolated weak flecks and pink-tinted zebra bars, never model-backed paint."""
    count = len(stats)
    area = stats[:, cv2.CC_STAT_AREA]
    size = np.maximum(stats[:, cv2.CC_STAT_WIDTH], stats[:, cv2.CC_STAT_HEIGHT])
    # Apply only in the near image. Keep any long edge, strong orange or model evidence
    # connected to the component, including paint passing through a crossing.
    protected = near_model | (saturation >= 112) | (red-blue >= 60)
    keep = np.zeros(count, dtype=bool)
    keep[ids[protected]] = True
    candidate = (valid > 0) & ~keep & (stats[:, cv2.CC_STAT_TOP] >= 150) & (size <= 48)
    if previous and not candidate.any():
        return

    # On the dark road a textured reflection can collapse to a single BEV pixel.
    # Retain flecks with either a clear red ridge or strong colour.
    accent = (difference >= 10) | (saturation >= 98) | (red-blue >= 36) | (red-green >= 55)
    accented = np.zeros(count, dtype=bool)
    accented[ids[accent]] = True
    fleck = candidate & ~accented & (size <= 14) & (area <= 40)

    # Require several separated, bright, low-saturation runs on neighbouring rows.
    # A single light area or the existence of a sign never clears paint.
    pale = ((green >= 130) & (blue >= 140) & (saturation <= 108) & (red-blue <= 58))
    runs = cv2.morphologyEx(pale.astype(np.uint8), cv2.MORPH_OPEN, np.ones((1,5),np.uint8))
    starts = ((runs[:,1:] > 0) & (runs[:,:-1] == 0)).sum(axis=1)
    striped = (starts >= 4) & (runs.sum(axis=1) >= 36)
    band = cv2.dilate(striped[:,None].astype(np.uint8), np.ones((11,1),np.uint8)) > 0
    bright = np.bincount(ids[pale & band], minlength=count)
    bars = candidate & (bright >= .75*area)
    if not previous:
        original = bars | fleck
        # A single specular pixel used to protect a whole stripe. Check the
        # colour of the group and the pale neighbourhood just outside its rim.
        # Never remove a component touching network evidence or saturated paint.
        fixed = np.zeros(count, dtype=bool)
        fixed[ids[near_model | (saturation >= 110) | (red-blue >= 76)]] = True
        near = (valid > 0) & ~fixed & (stats[:, cv2.CC_STAT_TOP] >= 165)
        rim = cv2.dilate(pale.astype(np.uint8), np.ones((5,5),np.uint8)) > 0
        # Slanted bars near the image corners end above the central stripe row.
        rim_band = cv2.dilate(band.astype(np.uint8), np.ones((17,1),np.uint8)) > 0
        adjacent = np.bincount(ids[rim & rim_band], minlength=count)
        bars |= near & (size <= 60) & (adjacent >= .65*area)

        # Reflections on the textured floor survive the colour test in small
        # disconnected clusters. Keep long, narrow fragments of actual tape.
        saturated = np.zeros(count, dtype=bool)
        saturated[ids[(saturation >= 92) | (red-blue >= 52) | (red-green >= 58)]] = True
        minor = np.minimum(stats[:, cv2.CC_STAT_WIDTH],stats[:, cv2.CC_STAT_HEIGHT])
        compact = (size <= 16) | ((size <= 40) & (minor >= 4) & (area <= 5*size))
        fleck |= near & ~saturated & compact & (area <= 135) & ~bars
        if cast_filter:
            # Pink reflections and zebra rims have more blue than green.
            # Use full-component colour tests so actual tape stays connected.
            orange_core = (red-blue >= 76) | ((red-blue >= 46) & (blue-green <= 4))
            preserve = np.zeros(count, dtype=bool)
            preserve[ids[near_model | orange_core]] = True
            local = (valid > 0) & ~preserve & (stats[:,cv2.CC_STAT_TOP] >= 165)
            pink_count = np.bincount(ids[blue-green >= 7], minlength=count)
            pink = pink_count >= .85 * area
            bars |= local & pink & (adjacent >= .70 * area) & (size <= 60)
            # A few mildly warm compression or lighting artefacts can occur at
            # the rim of a white bar. Require repeated pale bars and rule out
            # both learned paint and highly chromatic paint across the component.
            warm_count = np.bincount(ids[orange_core], minlength=count)
            foreground = stats[:, cv2.CC_STAT_TOP] >= 190
            strong_rim = foreground & (pink_count >= .90 * area)
            warm_limit = np.where(strong_rim, .08, .03)
            white_rim = ((valid > 0) & (stats[:, cv2.CC_STAT_TOP] >= 165) &
                         (size <= 60) & pink & (adjacent >= .85 * area) &
                         (warm_count <= warm_limit * area))
            veto = np.zeros(count, dtype=bool)
            veto[ids[near_model | (red-blue >= np.where(strong_rim[ids], 76, 62))]] = True
            bars |= white_rim & ~veto
            # Limit isolated reflections to the immediate foreground. Farther
            # fragments can contribute lateral observations to an entry arc.
            fleck |= local & foreground & pink & (size <= 40) & (area <= 4 * size) & (minor >= 4) & ~bars
        wide_glare = np.zeros(count,dtype=bool)
        if floor_filter:
            # Short, dim pink reflections on the vinyl floor in 104907.
            # Never crop the bumper region or discard an entire BEV row.
            # Reject whole isolated components only. Preserve model evidence,
            # long ridges, high chroma and coherent orange cores.
            top = stats[:,cv2.CC_STAT_TOP]
            candidates = ((valid > 0) & ~bars & ~fleck & (top >= 160) &
                          (size <= 48) & (minor >= 3) & (area <= 5*size))
            if candidates.any():
                protected = np.zeros(count,dtype=bool)
                protected[ids[near_model | (red-blue >= 60) | (saturation >= 102)]] = True
                core = (red-blue >= 46) & (blue-green <= 4)
                cores = np.bincount(ids[core],minlength=count)
                cool = np.bincount(ids[blue > green],minlength=count)
                dark = np.bincount(ids[red-blue < 35],minlength=count)
                glare = (candidates & ~protected & (cool >= .75*area) &
                         (cores <= .20*area) & ((top >= 195) | (dark == area)))
                valid[glare] = 0
                if diagnostics is not None and glare.any():
                    diagnostics['floor_glare'] = int(glare.sum())
            # Near the bumper, a reflection can cover a wider patch. Use
            # component colour proportions while preserving model-backed edges
            # and any saturated orange pixel. Recheck weak turns against the
            # original occupancy below, including these wider patches.
            wide = ((valid > 0) & ~bars & ~fleck & (top >= 195) &
                    (size >= 24) & (size <= 58) & (minor >= 7) & (area <= 330))
            if wide.any():
                protected = np.zeros(count,dtype=bool)
                protected[ids[near_model | (red-blue >= 76) | (saturation >= 116)]] = True
                pink = np.bincount(ids[blue > green],minlength=count)
                warm = np.bincount(ids[(red-blue >= 46) & (blue-green <= 4)],minlength=count)
                bright = np.bincount(ids[red-blue >= 60],minlength=count)
                wide_glare = (wide & ~protected & (pink >= .91*area)
                              & (warm <= .13*area) & (bright <= .04*area))
                valid[wide_glare] = 0
                if diagnostics is not None and wide_glare.any():
                    diagnostics['floor_glare_wide'] = int(wide_glare.sum())
        if diagnostics is not None:
            extra = ((bars | fleck) & ~original) | wide_glare
            diagnostics["extra_components"] = int(extra.sum())
            if extra.any():
                diagnostics["_extra"] = (ids, extra.astype(np.uint8))
    valid[fleck | bars] = 0
    if diagnostics is not None:
        diagnostics["zebra_components"] = int(bars.sum())
        diagnostics["weak_flecks"] = int(fleck.sum())


def orange_support(frame, raw_mask, refined_mask, chroma=False, clean=False, diagnostics=None, previous=False, cast_filter=False, floor_filter=False):
    """Keep model-supported paint and recover saturated edge segments cut at a corner."""
    small = cv2.resize(frame, (320, 240), interpolation=cv2.INTER_AREA)
    raw = cv2.resize(raw_mask.astype(np.uint8), (320, 240), interpolation=cv2.INTER_NEAREST) != 0
    refined = cv2.resize(refined_mask.astype(np.uint8), (320, 240), interpolation=cv2.INTER_NEAREST) != 0
    blue, green, red = cv2.split(small.astype(np.int16))
    hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
    hue, saturation = hsv[:, :, 0], hsv[:, :, 1]
    if floor_filter and diagnostics is not None:
        clipped = ((hsv[:, :, 2] >= 238) & (saturation <= 48)).astype(np.uint8)
        clipped[:100] = 0
        # A broad saturated patch removes usable floor detail. A thin white
        # crosswalk should still count as an observed surface.
        glare = cv2.morphologyEx(clipped, cv2.MORPH_OPEN, np.ones((11, 11), np.uint8))
        if glare.any():
            diagnostics['_glare_mask'] = glare
    warm = (hue <= 20) | (hue >= 165)
    near_raw = cv2.dilate(raw.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
    contrast = red - green
    strength = contrast.astype(np.float32)
    difference = strength - cv2.GaussianBlur(strength, (11, 9), 0)
    strong = warm & (contrast >= 30) & (red - blue >= 10) & (saturation >= 62) & (difference >= 4)
    weak = warm & (contrast >= 16) & (red - blue >= 5) & near_raw & (difference >= 2)
    if chroma:
        # Reject pink highlights whose red/blue contrast is weak locally.
        strength = np.minimum(contrast, 1.25 * (red - blue)).astype(np.float32)
        ridge = strength - cv2.GaussianBlur(strength, (13, 9), 0)
        strong = warm & (contrast >= 32) & (red-blue >= 18) & (saturation >= 70) & (ridge >= 9)
        weak = warm & (contrast >= 18) & (red-blue >= 9) & near_raw & (ridge >= 3)
    paint = (strong | weak | refined).astype(np.uint8)
    paint[:100] = 0
    paint = cv2.morphologyEx(paint, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    count, ids, stats, _ = cv2.connectedComponentsWithStats(paint)
    valid = np.zeros(count, dtype=np.uint8)
    valid[1:] = stats[1:, cv2.CC_STAT_AREA] >= 10
    if clean:
        _reject_floor_glare(ids, stats, valid, near_raw | refined, blue, green, red,
                            saturation, difference, diagnostics, previous, cast_filter, floor_filter)
    return valid[ids]


def crossing_targets(view, frame, paint, recover_center=False):
    """Look for a series of parallel white bars at an entrance to a lane."""
    image = cv2.resize(frame, (320, 240), interpolation=cv2.INTER_AREA)
    lightness = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    threshold = max(128., float(np.percentile(lightness[130:], 80)) + 17.)
    white = ((lightness >= threshold) & (hsv[:, :, 1] < 96)).astype(np.uint8)
    white[:102] = 0
    top = view.raster(white)
    top[cv2.dilate(paint, np.ones((7, 7), np.uint8)) != 0] = 0
    contours = cv2.findContours(top, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
    bars = []
    for contour in contours:
        (cx, cy), sizes, angle = cv2.minAreaRect(contour)
        wide, short = max(sizes), min(sizes)
        if not (3.2 <= wide <= 24. and .70 <= short <= 7. and wide >= 1.55 * short
                and cv2.contourArea(contour) >= .33 * wide * short):
            continue
        heading = math.radians(angle + (90. if sizes[1] > sizes[0] else 0.))
        bars.append(((cx, cy), (math.cos(heading), math.sin(heading))))
    if not 4 <= len(bars) <= 180:
        center = center_stripes(view, lightness, hsv[:, :, 1]) if recover_center else None
        return {0: center} if center is not None else {}
    centers, axes = (np.asarray(item, dtype=np.float32) for item in zip(*bars))
    delta = centers[None, :, :] - centers[:, None, :]
    parallel = np.abs(axes @ axes.T) > .90
    along = np.abs(np.einsum("ijk,ik->ij", delta, axes))
    transverse = np.linalg.norm(delta, axis=2)
    with_neighbors = parallel & (along < 5.6) & (transverse <= 57)
    found = {}
    for index in np.argsort(-with_neighbors.sum(axis=1)):
        group = centers[with_neighbors[index]]
        if len(group) < 4:
            break
        distances = np.sort(group @ np.array([-axes[index, 1], axes[index, 0]]))
        gaps = np.diff(distances)
        if (np.count_nonzero((gaps >= 1.1) & (gaps <= 8.5)) < 3 or np.ptp(distances) < 9):
            continue
        px, py = np.median(group, axis=0)
        x = (px-view.ORIGIN[0])/view.SCALE
        y = (view.ORIGIN[1]-py)/view.SCALE
        turn = abs(x) >= .18 and abs(axes[index, 0]) >= .48
        branch = (-1 if x < 0 else 1) if turn else 0
        if .19 < y < .95 and abs(x) < .78:
            previous = found.get(branch)
            if previous is None or previous[2] < len(group):
                found[branch] = (float(x), float(y), len(group))
    if recover_center and 0 not in found:
        center = center_stripes(view, lightness, hsv[:, :, 1])
        if center is not None:
            found[0] = center
    return found


def center_stripes(view, lightness, saturation):
    """Confirm a repeated central crossing before small bars disappear in BEV."""
    ridge = cv2.subtract(lightness, cv2.blur(lightness, (15, 13)))
    bright = ((lightness >= 106) & (saturation <= 128) & (ridge >= 19)).astype(np.uint8)
    bright[:102] = 0
    contours = cv2.findContours(bright, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
    if len(contours) > 350:
        return None
    pixels = []
    for contour in contours:
        (x, y), (a, b), angle = cv2.minAreaRect(contour)
        length, width = max(a, b), min(a, b)
        if not (4 <= length <= 30 and 1 <= width <= 9 and length >= 1.40*width
                and cv2.contourArea(contour) >= .40*width*length):
            continue
        direction = math.radians(angle + (90 if b > a else 0))
        if abs(math.sin(direction)) >= .52:
            pixels.append((x/320, y/240))
    if len(pixels) < 6:
        return None
    ground = view.project(pixels)
    ground = ground[(np.abs(ground[:, 0]) <= .30) & (ground[:, 1] >= .26) & (ground[:, 1] <= .68)]
    groups = []
    for _, depth in ground:
        match = ground[np.abs(ground[:, 1]-depth) <= .038]
        if len(match) < 6:
            continue
        x = np.sort(match[:, 0])
        gaps = np.diff(x)
        if x[0] <= -.08 and x[-1] >= .08 and np.count_nonzero((gaps >= .016) & (gaps <= .085)) >= 5:
            groups.append((len(x), -float(np.ptp(match[:, 1])), float(np.median(x)), float(np.median(match[:, 1]))))
    if not groups:
        return None
    count, _, x, y = max(groups)
    return (x, y, count)


def lane_bands(view, paint):
    """Estimate a local centerline from successive paired bands in the ground view."""
    samples = []
    center = 0.
    for forward in np.arange(.20, .61, .055):
        y, _ = view.indices(0., forward)
        tiles = paint[max(0, y-2):y+3].max(axis=0)
        xs = (np.flatnonzero(tiles) - view.ORIGIN[0]) / view.SCALE
        left = xs[(xs < center-.10) & (xs > center-.60)]
        right = xs[(xs > center+.10) & (xs < center+.60)]
        if left.size and right.size and .37 <= right[0]-left[-1] <= .83:
            observed = (right[0]+left[-1])/2
        elif not samples or left.size == right.size == 0:
            continue
        elif left.size and not right.size:
            observed = left[-1]+view.width/2
        elif right.size and not left.size:
            observed = right[0]-view.width/2
        else:
            continue
        if abs(observed-center) > .13:
            continue
        samples.append((float(forward), float(observed), bool(left.size and right.size)))
        center = float(observed)
    if len(samples) < 4 or sum(row[2] for row in samples) < 2:
        return None
    y, x, paired = np.asarray(samples).T
    if y[-1]-y[0] < .16:
        return None
    design = np.column_stack((y*y, y, np.ones_like(y)))
    candidates = []
    for first, middle, last in combinations(range(len(y)), 3):
        if y[last]-y[first] < .15:
            continue
        indices = [first, middle, last]
        curve = np.linalg.solve(design[indices], x[indices])
        residual = np.abs(design @ curve-x)
        keep = residual < .055
        candidates.append((float((keep*(1.+paired)).sum()), -float(residual[keep].mean()), keep))
    if not candidates:
        return None
    _, _, keep = max(candidates, key=lambda row: row[:2])
    if keep.sum() < 4 or paired[keep].sum() < 2:
        return None
    curve, _, _, _ = np.linalg.lstsq(design[keep], x[keep], rcond=None)
    return curve, float(y[keep][0]), float(y[keep][-1])


class Arcs:
    """Evaluate forward arcs by observed clearance and lateral boundary support."""

    def __init__(self, view, symmetric=False):
        self.view = view
        self.contact = None
        self.road = None
        self.first_touch = None
        self.side_distances = None
        self.usable_samples = None
        self.visible_prefix = None
        immediate = np.linspace(-view.max_steer, view.max_steer, 25)
        if symmetric:
            # linspace(±.45) can yield +.149999... and -.150000... .
            immediate = np.round(immediate, 12)
        turning = immediate[np.abs(immediate) >= .15]
        angles = np.concatenate((immediate, turning, turning))
        self.delay = np.repeat([0., .09, .18], [len(immediate), len(turning), len(turning)])
        self.steer = np.where(self.delay == 0, angles, 0.)
        self.curve = np.tan(angles) / view.wheelbase
        distance = np.linspace(0., .68, 35)
        turning_distance = np.maximum(0., distance-self.delay[:, None])
        turn = self.curve[:, None] * turning_distance
        k = np.where(self.curve == 0, 1., self.curve)[:, None]
        self.x = (1 - np.cos(turn)) / k
        part_straight = np.minimum(distance, self.delay[:, None])
        self.y = np.where(self.curve[:, None] == 0, distance[None, :], part_straight + np.sin(turn) / k)
        self.sine, self.cosine = np.sin(turn), np.cos(turn)
        self.distance = distance
        self.branch = np.where(self.curve > .77, 1, np.where(self.curve < -.77, -1, 0))
        end_range = np.flatnonzero((distance >= .19) & (distance <= .64))
        self.read_range = end_range[::2]
        self.side_offsets = np.arange(.08, .68, .01)
        # The side rays score the alignment of visible boundaries. The sweep tests
        # the sides, front and rear of the vehicle along the projected arc.
        f = self.read_range
        x, y = self.x[:, f, None], self.y[:, f, None]
        sine, cosine = self.sine[:, f, None], self.cosine[:, f, None]
        self.left = view.indices(x - self.side_offsets * cosine, y + self.side_offsets * sine)
        self.right = view.indices(x + self.side_offsets * cosine, y - self.side_offsets * sine)
        lateral = np.asarray([-view.half_width - .025, 0., view.half_width + .025])
        forward = np.asarray([-.035, 0., view.wheelbase / 2., view.wheelbase + .035])[:, None]
        x = self.x[:, :, None, None] + self.sine[:, :, None, None] * forward + self.cosine[:, :, None, None] * lateral
        y = self.y[:, :, None, None] + self.cosine[:, :, None, None] * forward - self.sine[:, :, None, None] * lateral
        self.sweep = view.indices(x, y)
        self.probe = view.indices(self.x, self.y)

    def blocker(self, index, step):
        """Closest painted grid sample to the first colliding body sample, for diagnostics."""
        if self.road is None or self.contact is None or not self.contact[index]:
            return None
        sample = self.first_touch[index]
        y, x = (int(axis[index, step].ravel()[sample]) for axis in self.sweep)
        x0, y0 = max(0,x-3), max(0,y-3)
        yy, xx = np.nonzero(self.road[y0:y+4,x0:x+4])
        if len(xx) == 0:
            return None
        yy, xx = yy+y0, xx+x0
        i = int(np.argmin((xx-x)**2 + (yy-y)**2))
        ox, oy = self.view.ORIGIN
        point = [int(xx[i])-ox, oy-int(yy[i])]
        pixel = self.view.pixel(np.asarray([point])/self.view.SCALE, self.view.calibration_frame[::-1])[0]
        return dict(at_m=round(float(self.distance[step]), 3), body_cm=[x-ox, oy-y],
                    paint_cm=point, approx_uv=np.rint(pixel).astype(int).tolist())

    def pursuit(self, index, clearance, junction):
        sharpness = min(1., abs(self.curve[index])/2.4)
        ahead = min(clearance, .51-.22*sharpness, .36 if junction else .54)
        point = int(np.argmin(np.abs(self.distance-ahead)))
        x, y = self.x[index, point], self.y[index, point]
        if x*x + y*y <= 1e-7:
            return 0.
        return math.atan(2.*self.view.wheelbase*x/(x*x+y*y))

    def assess(self, road, observed, crossings):
        clearance = cv2.distanceTransform(1 - road, cv2.DIST_L2, 3) / self.view.SCALE
        self.road = road
        test = (clearance[self.sweep] < .021) & (observed[self.sweep] != 0)
        touches = test.any(axis=(2, 3))
        hidden = observed[self.probe] == 0
        blockers = touches | (hidden & (self.distance[None, :] >= .26))
        end = np.where(blockers, np.arange(self.distance.size), self.distance.size).min(axis=1) - 1
        stop_at = np.minimum(end + 1, len(self.distance)-1)
        self.contact = (end < len(self.distance)-1) & touches[np.arange(len(end)), stop_at]
        self.first_touch = test[np.arange(len(end)),stop_at].reshape(len(end), -1).argmax(axis=1)
        self.visible_prefix = ((~hidden) & (np.arange(len(self.distance))[None, :] <= end[:, None])).any(axis=1)
        centers_seen = (observed[self.probe] != 0).any(axis=1)

        left = (road[self.left] != 0)
        right = (road[self.right] != 0)
        has_left = left.any(axis=2)
        has_right = right.any(axis=2)
        a = np.where(has_left, self.side_offsets[left.argmax(axis=2)], 0.)
        b = np.where(has_right, self.side_offsets[right.argmax(axis=2)], 0.)
        both = has_left & has_right
        plausible = both & (a + b >= .37) & (a + b <= .88)
        one = has_left ^ has_right
        width = self.view.width
        loss_both = .75 * np.abs(a-b) + .42 * np.abs(a+b-width)
        loss_one = np.abs(np.where(has_left, a, b)-width/2) + .14
        usable = self.read_range[None, :] <= end[:, None]
        self.side_distances = (a, b)
        self.usable_samples = usable
        support = (plausible | one) & usable
        segment_loss = np.where(plausible, loss_both, np.where(one, loss_one, .46))
        mean_loss = (np.where(usable, segment_loss, 0.)).sum(axis=1) / np.maximum(1, usable.sum(axis=1))
        travel = np.where(end >= 0, self.distance[np.maximum(end, 0)], 0.)
        paired = (plausible & usable).sum(axis=1)
        good_one = (one & (loss_one < .29) & usable).sum(axis=1)
        viable = centers_seen & (travel >= .27) & ((paired >= 2) | (good_one >= 3) | (support.sum(axis=1) >= 5))
        score = 2.70 * travel - 1.65 * mean_loss + .05 * paired - .20 * np.abs(self.steer) - .22*self.delay
        crossing_support = np.zeros(len(self.steer), dtype=bool)
        for branch, (x, y, _) in crossings.items():
            if branch == 0:
                continue
            distances = np.hypot(self.x-x, self.y-y)
            visible = np.arange(len(self.distance))[None, :] <= end[:, None]
            close = np.where(visible, distances, np.inf).min(axis=1)
            connects = (self.branch == branch) & (close < .32) & centers_seen & (travel >= .28)
            crossing_support |= connects
            score += np.where(connects, .83 - close, 0.)
        viable |= crossing_support
        return score, viable, travel, end, paired, good_one, crossing_support


class Junction:
    """Confirm nearby signs over time and retain a committed branch through the corner."""

    def __init__(self):
        self.pending = None
        self.votes = 0
        self.observed_at = None
        self.last_sign = None
        self.rule = None
        self.committed = None
        self.centered = 0
        self.seen_turn = False

    @staticmethod
    def candidate(view, signs, shape, lane=None, in_lane_only=False, held_side=None):
        height, width = shape[:2]
        positions = []
        if in_lane_only and lane is None:
            return None
        for sign in signs:
            x1, y1, x2, y2 = sign["bbox"]
            h = (y2 - y1) / height
            if (h < .045 or y2 <= height * .36 or
                    (sign.get("source") not in ("arrow", "color") and sign.get("score", 0.) < .36)):
                continue
            ground_uv = ((x1+x2)/(2*width), (y2 + .65*(y2-y1))/height)
            if not .46 < ground_uv[1] <= .97:
                continue
            x, y = view.project([ground_uv])[0]
            if not (abs(x) < .70 and .17 < y < 1.03):
                continue
            name = sign["class"]
            if name != "no_entry" and name not in ARROWS:
                continue
            # Map the post to the outgoing mouth. The center interval accounts
            # for posts mounted at the right edge of the straight corridor.
            lateral = float(x)
            if in_lane_only:
                curve, near, far = lane
                # Use the current paired lane. Beyond its samples extend the
                # tangent only a short distance to include posts at the edge.
                if not near-.14 <= y <= far+.23:
                    continue
                anchor = np.clip(y, near, far)
                slope = float(np.clip(2.*curve[0]*anchor+curve[1],-.40,.40))
                center = np.polyval(curve, anchor) + slope*(y-anchor)
                lateral -= float(center)
                if abs(lateral) > view.width/2. + .07:
                    continue
            branch = (-1 if lateral < -.23 else 1 if lateral > (.25 if in_lane_only else .43)
                      else 0) if name == "no_entry" else ARROWS[name]
            if in_lane_only:
                positions.append((math.hypot(float(x),float(y)), -float(sign.get("score",0.)),
                                  name, branch, float(x), float(y)))
                continue
            side_penalty = 0.12 if x < -.12 and name != "no_entry" else 0.
            positions.append((float(y) + side_penalty, name, branch, float(x), float(y)))
        positions.sort()
        if not positions:
            return None
        first = positions[0]
        if in_lane_only:
            if held_side is not None:
                blocking = next((row for row in positions if row[2:4] == ('no_entry', held_side)), None)
                if blocking is not None:
                    return blocking[2:]
            return first[2:]
        if any(other[1:3] != first[1:3] and other[0]-first[0] < .12 for other in positions[1:]):
            return ("ambiguous", None, 0., first[-1])
        return first[1:]

    def observe(self, now, observation):
        if observation is None:
            self.pending, self.votes = None, 0
            return
        key = observation[:2]
        same = (self.pending is not None and self.pending[:2] == key
                and self.observed_at is not None and 0. < now-self.observed_at <= .85
                and math.hypot(self.pending[2]-observation[2], self.pending[3]-observation[3]) < .25)
        self.votes = self.votes + 1 if same else 1
        self.pending, self.observed_at = observation, now
        if self.votes >= 2 and (self.committed is None or key == self.rule[:2]):
            if self.rule is not None and key == self.rule[:2]:
                distance = .6 * self.rule[3] + .4 * observation[3]
                observation = observation[:3] + (distance,)
            self.rule = observation
            self.last_sign = now

    def current(self, now):
        if self.committed is not None and now-self.committed > 3.8 and now-self.last_sign > .90:
            self.committed = None
        if self.rule is not None and self.committed is None and now-self.last_sign > 1.15:
            self.rule = None
        return self.rule

    def update(self, now, branch, angle, paired, eligible, track_detour=False):
        if self.committed is None:
            if self.rule is None or not eligible:
                return
            self.committed = now
            self.seen_turn = False
            self.centered = 0
        if self.rule is None:
            return
        self.seen_turn |= abs(angle) > .18
        self.centered = self.centered + 1 if paired >= 3 and abs(angle) < .16 else 0
        elapsed = now - self.committed
        # With no_entry the rule describes the forbidden direction, not the route.
        exit_branch = branch if track_detour and self.rule[0] == "no_entry" else self.rule[1]
        if (elapsed > 1.2 and now-self.last_sign > .75 and self.centered >= 3
                and (exit_branch == 0 or self.seen_turn)):
            self.rule = self.committed = None
            self.pending, self.votes = None, 0


class LaneController:
    def __init__(self, config, speed=TEST_SPEED, variant="A", trace=False, tee="stop"):
        use_guard = variant == "r5"
        if use_guard:
            variant = "clean"
        if variant not in ("A", "B", "filter", "clean", "clean_prev", "clean_r2", "clean_r3"):
            raise ValueError("Unknown lane controller variant")
        self.variant = variant
        self.trace = trace
        self.memory = None
        self.view = GroundView(config)
        self.guard = TurnGuard(self.view,tee) if use_guard else None
        self.tee = tee
        self.restart_count = 0
        self.restart_at = None
        self.restart_scan = None
        self.arcs = Arcs(self.view, symmetric=variant in ("B","clean","clean_prev","clean_r2", "clean_r3"))
        self.speed = min(R5_SPEED_LIMIT if use_guard else TEST_SPEED, max(.05, float(speed)))
        self.cruise_since = None
        self.cruise_speed = 0.
        self.last_speed_time = None
        self.last_sign_seen = float('-inf')
        self.junction = Junction()
        self.last = 0.
        self.previous_time = None
        self.last_boundary = None
        self.detour_branch = None
        self.visible_by_shape = None
        self.diagnostics = {}

    def _continuity(self, now):
        """Score only current paths. The motion estimate is never clearance evidence."""
        if self.memory is None:
            return None
        at, index, speed, steering, length = self.memory
        dt = now - at
        if not 0. < dt <= .4:
            self.memory = None
            return None
        arcs = self.arcs
        ds = speed * dt
        yaw = ds * math.tan(steering) / self.view.wheelbase
        c, s = math.cos(yaw), math.sin(yaw)
        ahead = np.array([.12, .18, .24, .30])
        ahead = ahead[ahead + ds <= length]
        if len(ahead) < 2:
            return None
        x = np.interp(ahead+ds, arcs.distance, arcs.x[index]) - ds*math.sin(yaw/2.)
        y = np.interp(ahead+ds, arcs.distance, arcs.y[index]) - ds*math.cos(yaw/2.)
        samples = np.rint(ahead/.02).astype(int)
        return np.max(np.hypot(arcs.x[:, samples] - (c*x-s*y),
                               arcs.y[:, samples] - (s*x+c*y)), axis=1)

    def _single_edge_paths(self, now, travel, paired, model_mask, approach=False):
        """Find slow, immediate paths parallel to a rail still visible now."""
        arcs = self.arcs
        immediate = arcs.delay == 0.
        # Arcs with no visible sweep or paint inside the near footprint
        # cannot use either current side evidence or previous lane history.
        options = (immediate & (np.abs(arcs.steer) <= .1125) & (travel >= .30)
                   & arcs.visible_prefix & (paired < 3))
        if not options.any():
            return options, np.zeros_like(travel)
        recent = (self.last_boundary is not None and 0. < now-self.last_boundary <= .65
                  and abs(self.last) <= .15)
        width = self.view.width / 2.
        residual = np.full(len(travel), np.inf)
        for distances, rays in zip(arcs.side_distances, (arcs.left,arcs.right)):
            tolerance = .15 if approach else .105
            close = (np.abs(distances-width) <= tolerance) & arcs.usable_samples
            # On cold start, require four consistent samples and verify that
            # the segmentation also sees the edge. History only reduces the
            # count; it cannot provide evidence in an empty current frame.
            count = 3 if recent or approach else 4
            candidates = np.flatnonzero(options & (close.sum(axis=1) >= count))
            if not candidates.size:
                continue
            for k in range(distances.shape[1]-count+1):
                span = slice(k,k+count)
                group = distances[candidates,span]
                stable = close[candidates,span].all(axis=1) & (np.ptp(group,axis=1) <= .065)
                if not stable.any():
                    continue
                indexes = candidates[stable]
                if not recent or approach:
                    if model_mask is None:
                        continue
                    clean_rays = tuple(axis[indexes,span] for axis in rays)
                    ray_distances = arcs.side_offsets[np.newaxis,np.newaxis,:]
                    model_edge = ((model_mask[clean_rays] != 0) &
                                  (np.abs(ray_distances-distances[indexes,span,None]) <= .04))
                    indexes = indexes[(model_edge.any(axis=2).sum(axis=1) >= 2)]
                if indexes.size:
                    error = np.abs(distances[indexes,span]-width).mean(axis=1)
                    residual[indexes] = np.minimum(residual[indexes],error)
        return np.isfinite(residual), residual

    def _trace(self, motion, viable, short, travel, end, paired, one, crossing, rule, hit=None):
        arcs = self.arcs
        relevant = np.ones(len(travel), dtype=bool)
        if rule is not None and rule[1] is not None:
            relevant = arcs.branch == rule[1]
            if rule[0] == "no_entry":
                relevant = ~relevant
        indices = np.flatnonzero(relevant)
        best = int(indices[np.argmax(travel[indices])])
        def reason(i):
            if motion[i]:
                return "CANDIDATE"
            if rule is not None and rule[0] == "no_entry" and arcs.branch[i] == rule[1]:
                return "FORBIDDEN"
            if (self.variant == "B" and arcs.visible_prefix is not None and
                    not arcs.visible_prefix[i] and arcs.contact is not None and not arcs.contact[i]):
                return "OUTSIDE_VISIBLE_BEV"
            if travel[i] < SHORT_TURN_M:
                return "FOOTPRINT_BLOCKED" if arcs.contact is not None and arcs.contact[i] else "OUTSIDE_VISIBLE_BEV"
            if not (viable[i] or short[i]):
                return "ARC_TOO_SHORT" if travel[i] < .27 else "LOW_EDGE_SUPPORT"
            return "ROUTE_OR_PHASE"
        def describe(i):
            return dict(index=int(i), direction=DIRECTIONS[int(arcs.branch[i])],
                        steer=round(float(math.atan(self.view.wheelbase*arcs.curve[i])), 4),
                        lead_m=float(arcs.delay[i]), clear_m=round(float(travel[i]), 3),
                        pairs=int(paired[i]), single=int(one[i]), mouth=bool(crossing[i]),
                        stop_at=("HORIZON" if end[i] == len(arcs.distance)-1 else
                                 "FOOTPRINT" if arcs.contact is not None and arcs.contact[i] else "FOV"),
                        reason=reason(i))
        self.diagnostics.update(variant=self.variant, best_clear=describe(best),
                                committed=self.junction.committed is not None,
                                selected=None if hit is None else describe(hit))
        if hit is None:
            self.diagnostics["blocker"] = arcs.blocker(best, int(end[best])+1)
        if self.trace:
            self.diagnostics["arcs"] = [describe(i) for i in range(len(travel))]

    def _hold(self, status, branch=None):
        self.memory = None
        self.diagnostics["stop_reason"] = status
        if status in ("branch_unseen", "lane_unseen"):
            self.diagnostics["stop_reason"] = self.diagnostics["best_clear"]["reason"]
        return _stop(status, branch)

    def step(self, frame, raw, refined, signs, now):
        if self.guard is None:
            return self._step(frame,raw,refined,signs,now)
        guard=self.guard
        guard.before(frame,now)
        result=self._step(frame,raw,refined,signs,now)
        result=self._limit_speed(now,result)
        guard.record(frame,now,result)
        self.diagnostics['turn']=guard.describe()
        self.diagnostics['variant']='r5'
        return result

    def reset_cruise(self):
        self.cruise_since = self.last_speed_time = None
        self.cruise_speed = 0.

    def operator_restart(self, now, fresh, signs, requested):
        """Require a stopped, unsigned, newly positioned car and an explicit RESET."""
        g = self.guard
        allowed = (g.side and g.expired in ('turn_unverified','turn_reposition','turn_motion_mismatch')
                   and self.junction.rule is None and not g.conflict_count and not g.conflict_forbidden
                   and not g.sent[0] and fresh and self.diagnostics.get('restart_lane')
                   and now-self.last_sign_seen >= .85)
        if not allowed or self.restart_at is None or not 0. < now-self.restart_at <= .40:
            self.restart_count = 0
            self.restart_scan = None
        self.restart_at = now
        if allowed:
            self.restart_count += 1
            if signs is not None and not signs:
                self.restart_scan = now
        ready = (self.restart_count >= 4 and self.restart_scan is not None
                 and now-self.restart_scan <= .55)
        if g.expired:
            self.diagnostics['restart_ready'] = ready
        if not requested or not ready:
            return False
        # The current stop packet remains zero. Start a new evaluation on
        # the next frame. Never mark the abandoned turn as exit_confirmed.
        self.guard = TurnGuard(self.view,self.tee)
        self.guard.seq = g.seq
        self.junction = Junction()
        self.last = 0.
        self.last_boundary = self.detour_branch = self.memory = None
        self.restart_count = 0
        self.restart_at = self.restart_scan = None
        self.last_sign_seen = now
        self.reset_cruise()
        self.diagnostics['operator_reset'] = True
        return True

    def _limit_speed(self, now, decision):
        """Allow the higher ceiling only after sustained, well-observed straight travel."""
        dt = now-self.last_speed_time if self.last_speed_time is not None else 0.
        if not 0. < dt <= .30:
            self.reset_cruise()
            dt = 0.
        self.last_speed_time = now
        blockers = self.diagnostics.pop("_cruise_blockers", ["no_valid_path"])
        eligible = not blockers
        if self.speed > TURN_SPEED:
            self.diagnostics["cruise_eligible"] = eligible
            self.diagnostics["cruise_blockers"] = blockers
        if not eligible:
            self.cruise_since = None
            self.cruise_speed = min(decision.speed, TURN_SPEED)
            return decision._replace(speed=self.cruise_speed)
        if self.cruise_since is None:
            self.cruise_since = now
        if now-self.cruise_since < .40:
            self.cruise_speed = min(decision.speed, TURN_SPEED)
        else:
            self.cruise_speed = min(decision.speed, self.cruise_speed + .35*dt)
        return decision._replace(speed=self.cruise_speed)

    def _step(self, frame, raw, refined, signs, now):
        if self.previous_time is not None and (now-self.previous_time < 0 or now-self.previous_time > .90):
            self.junction = Junction()
            self.memory = None
            self.last = 0.
            self.last_boundary = None
            self.detour_branch = None
        self.previous_time = now
        guard = self.guard
        obs = None
        if guard is not None:
            rule = self.junction.rule if guard.side or guard.entry else self.junction.current(now)
        elif signs is not None:
            obs = self.junction.candidate(self.view, signs, frame.shape)
            self.junction.observe(now, obs)
        if guard is None:
            rule = self.junction.current(now)
        removed = {"zebra_components": 0, "weak_flecks": 0}
        paint = orange_support(frame, raw, refined, chroma=self.variant in ("B", "filter"),
                               clean=self.variant in ("clean","clean_prev","clean_r2", "clean_r3"), diagnostics=removed,
                               previous=self.variant == "clean_prev", cast_filter=self.variant == "clean",
                               floor_filter=guard is not None)
        extra = removed.pop("_extra", None)
        glare = removed.pop('_glare_mask', None)
        if self.visible_by_shape is None:
            image_roi = np.ones((240, 320), np.uint8)
            image_roi[:100] = 0
            self.visible_by_shape = self.view.raster(image_roi)
        close_kernel = np.ones((5, 5), np.uint8)
        road = cv2.morphologyEx(self.view.raster(paint), cv2.MORPH_CLOSE, close_kernel)
        bars={}
        if guard is not None and signs:
            initial_lane = lane_bands(self.view, road)
            held_side = guard.side or (guard.entry[1] if guard.entry else None)
            obs = self.junction.candidate(self.view, signs, frame.shape, initial_lane,
                                          in_lane_only=True, held_side=held_side)
        if guard is not None and signs is not None:
            if obs is not None:
                self.last_sign_seen = now
            if guard.side or guard.entry:
                if guard.observe(obs, now, self.junction.rule, nearest=True):
                    self.junction.rule = obs
                    self.junction.last_sign = now
            elif now >= guard.rearm or (obs and obs[0] == 'no_entry'):
                self.junction.observe(now, obs)
            rule = self.junction.rule if guard.side or guard.entry else self.junction.current(now)
        if guard is not None:
            alternate,marks,n_rims=side_stripes(self.view,frame,paint)
            if marks:
                # Apply the special filter only at a T or a signalled side turn.
                use=guard.side or (rule and rule[0] in ("turn_left_only","turn_right_only"))
                if not use:
                    use=transverse(self.view,road,self.visible_by_shape)[0] is not None
                if use:
                    paint,bars=alternate,marks
                    if n_rims:
                        road = cv2.morphologyEx(self.view.raster(paint), cv2.MORPH_CLOSE, close_kernel)
                    removed["stripe_rim_pixels"]=n_rims
        self.support = paint
        paint = road
        direct = guard is not None and rule is not None and rule[0] in ('turn_left_only', 'turn_right_only')
        crossings = crossing_targets(self.view, frame, paint, recover_center=direct and not guard.side)
        if bars:
            for direction,mark in bars.items():
                if direction not in crossings or crossings[direction][2]<mark[2]:
                    crossings[direction]=mark
        score, viable, travel, end, paired, one, crossing = self.arcs.assess(paint, self.visible_by_shape, crossings)
        branches, steering = self.arcs.branch, self.arcs.steer
        motion = viable.copy()
        immediate = self.arcs.delay == 0.
        recent_pair = self.last_boundary is not None and now-self.last_boundary <= .56
        consistent_turn = (self.junction.committed is not None) & (abs(self.last) >= .15) & (
            np.abs(steering-self.last) <= .115)
        short = (immediate & (branches != 0) & (travel >= SHORT_TURN_M)
                 & ((paired >= 2) | crossing | ((paired >= 1) & (one >= 1))
                    | ((one >= 2) & (recent_pair | consistent_turn))))
        continuity = self._continuity(now) if self.variant == "B" else None
        if self.variant in ("B","clean","clean_prev","clean_r2", "clean_r3") and self.arcs.visible_prefix is not None:
            short &= self.arcs.visible_prefix
        if self.variant == "B":
            # Never treat a steering angle saved before a long stop as recent evidence.
            short &= ((paired >= 1) | crossing | recent_pair |
                      ((continuity <= .025) if continuity is not None else False))
        status = "follow"
        preferred = None
        eligible = False
        use_short_turn = False
        self.diagnostics = {
            "removed": removed,
            "side_bars": {DIRECTIONS[k]:v for k,v in bars.items()},
            "observed_crossings": [DIRECTIONS[key] for key in sorted(crossings)],
            "sign_distance_m": round(rule[3], 3) if rule is not None else None,
        }
        if guard is not None and signs is not None:
            self.diagnostics["nearest_lane_sign"] = obs
        if rule is not None and rule[1] is not None:
            branch = branches == rule[1]
            self.diagnostics.update(
                branch_clear_m=round(float(travel[branch].max()), 3),
                branch_long=int(np.count_nonzero(branch & viable)),
                branch_short=int(np.count_nonzero(branch & short)),
            )
        if rule is None:
            self.detour_branch = None
        guarded = (guard.plan(self, paint, crossings, now, rule, viable, short, travel, paired, one,
                              crossing, score, recent_pair, lane_bands, refined) if guard is not None else None)
        rail_paths = None
        if (guard is not None and guarded is None and guard.line is None and
                not any(key != 0 for key in crossings) and rule is None and
                (self.junction.votes == 0 or now-self.junction.observed_at >= .85)):
            paired_paths = (motion & immediate & (branches == 0) & (paired >= 3)
                            & (travel >= .37))
            if not paired_paths.any():
                model = cv2.resize(refined.astype(np.uint8),(320,240),interpolation=cv2.INTER_NEAREST)
                model[:100] = 0
                rail_paths, rail_error = self._single_edge_paths(now, travel, paired, self.view.raster(model))
                if rail_paths.any():
                    motion |= rail_paths
                    # A checked near-straight arc with a continuous rail should
                    # beat a sharp arc assembled from disconnected flecks.
                    score[rail_paths] += .60 - 3.5 * rail_error[rail_paths]
        if guarded is not None:
            motion, status, preferred = guarded
            if guard.expired and guard.side:
                central = (immediate & (np.abs(steering) <= .075) & (paired >= 6) &
                           (travel >= .60) & self.arcs.visible_prefix & viable)
                self.diagnostics['restart_lane'] = bool(central.any() and not any(k != 0 for k in crossings) and
                    not bars and guard.line is None and not (removed.get('floor_glare') or removed.get('floor_glare_wide')))
            if not motion.any():
                self._trace(motion, viable, short, travel, end, paired, one, crossing, rule)
                if status == 'approach_blocked':
                    center = immediate & (np.abs(steering) <= .075)
                    checked = int(np.argmax(np.where(center,travel,-np.inf)))
                    self.diagnostics['approach_blocker'] = self.arcs.blocker(checked,int(end[checked])+1)
                return self._hold(status, DIRECTIONS.get(preferred))
        elif rule is not None:
            name, preferred, _, distance = rule
            if name == "ambiguous":
                self._trace(np.zeros_like(motion), viable, short, travel, end, paired, one, crossing, rule)
                return self._hold("sign_conflict")
            if name == "no_entry":
                motion &= branches != preferred
                if self.detour_branch is not None:
                    # Keep the selected detour during the approach. If it closes,
                    # explicitly stop before committing to another route.
                    motion &= branches == self.detour_branch
                status = "no_entry_detour"
                eligible = True
            elif self.junction.committed is not None:
                route = branches == preferred
                desired = route & viable & immediate
                observed_turn = route & short
                approach = route & viable & ~immediate & (travel >= .32)
                if desired.any():
                    motion = desired | observed_turn
                    status = "committed"
                elif observed_turn.any():
                    motion = observed_turn
                    use_short_turn = True
                    status = "short_turn"
                elif approach.any():
                    # A checked lead-in can remain available when the camera can
                    # already see the next arc but the vehicle has not reached it.
                    motion = approach
                    status = "approach_branch"
                else:
                    can_recover = preferred == 0 or now-self.junction.committed >= .40
                    motion &= can_recover & (branches == 0) & immediate & (paired >= 3)
                    status = "recover_lane"
            else:
                turn = branches == preferred
                clear_turn = turn & viable & (travel >= .43)
                reachable = turn & viable & (clear_turn | crossing)
                near_turn = turn & short
                if preferred != 0 and -preferred in crossings and preferred not in crossings:
                    reachable &= False
                    near_turn &= False
                # The approach planner already allows a lead-in below 60 cm.
                # In that same window, prefer a supported immediate arc over
                # another straight lead-in if the near section is visible.
                start_distance = .57
                if self.variant in ("clean", "clean_r3") and .57 < distance < .60:
                    near_turn &= (travel >= .32) & (paired >= 1) & ((paired >= 2) | (one >= 1))
                    if (reachable & ~immediate).any() and near_turn.any():
                        start_distance = .60
                if preferred and near_turn.any() and distance <= start_distance:
                    # Start steering on the visible prefix instead of waiting to
                    # see the far exit while stopped at the mouth of the curve.
                    motion = near_turn if distance > .57 else near_turn | (reachable & immediate)
                    status, eligible, use_short_turn = "short_turn", True, True
                elif reachable.any() and distance < (.60 if preferred else .78):
                    motion = reachable
                    status, eligible = "select_branch", True
                elif distance >= .37:
                    motion &= (branches == 0) & (travel >= .30)
                    status = "approach_branch"
                else:
                    motion &= False
                    status = "branch_unseen"

        # A newly cleared surface is not by itself evidence of a turn.
        # On a single edge, require the mouth or a recent pair in a committed turn.
        if extra is not None and motion.any() and not (recent_pair and self.junction.committed is not None):
            weak = motion & (paired == 0) & ~crossing & (branches != 0)
            if self.variant == "clean":
                # A nominally straight candidate can still steer by 0.1125 rad.
                # Require paired edges for that correction if its first 24 cm
                # were blocked before filtering. Leave gentle centering available.
                correction = (branches == 0) & (np.abs(steering) > .09)
                weak |= motion & correction & (paired < 2) & ~crossing
            if weak.any():
                ids, extra_ids = extra
                old = self.view.raster(self.support | extra_ids[ids])
                old = cv2.morphologyEx(old, cv2.MORPH_CLOSE, np.ones((5, 5),np.uint8))
                distance = cv2.distanceTransform(1-old, cv2.DIST_L2, 3) / self.view.SCALE
                # Only block a weak turn that depended on the removed pixels in
                # the first 24 cm. Evidence well outside its path is irrelevant.
                sy, sx = self.arcs.sweep
                prefix = self.arcs.distance <= SHORT_TURN_M
                cells = (sy[:,prefix], sx[:,prefix])
                masked = ((distance[cells] < .021) & (self.visible_by_shape[cells] != 0)).any(axis=(1,2,3))
                motion &= ~(weak & masked)
                self.diagnostics["weak_turns_rejected"] = int((weak & masked).sum())
                if not motion.any():
                    self._trace(motion, viable, short, travel, end, paired, one, crossing, rule)
                    return self._hold("one_edge_uncertain", DIRECTIONS.get(preferred))

        if not motion.any():
            self._trace(motion, viable, short, travel, end, paired, one, crossing, rule)
            if rule is not None:
                if (self.variant == "B" and rule[0] == "no_entry" and
                        (viable & (branches != preferred)).any()):
                    # Stop first. On a later observation, re-evaluate other legal exits.
                    self.detour_branch = None
                    return self._hold("detour_blocked", DIRECTIONS.get(preferred))
                return self._hold("no_legal_branch" if rule[0] == "no_entry" else "branch_unseen", DIRECTIONS.get(preferred))
            self.last *= .70
            return self._hold("lane_unseen")

        smooth = score - .48 * np.abs(steering-self.last)
        if continuity is not None:
            smooth -= 2.0 * np.minimum(continuity, .08)
        centerline = lane_bands(self.view, paint) if rule is None and not crossings else None
        if centerline is not None:
            curve, near, far = centerline
            samples = (self.arcs.y >= near) & (self.arcs.y <= far)
            deviation = abs(self.arcs.x - np.polyval(curve, self.arcs.y))
            smooth -= .78 * (deviation*samples).sum(axis=1) / np.maximum(1, samples.sum(axis=1))
        hit = int(np.argmax(np.where(motion, smooth, -np.inf)))
        self._trace(motion, viable, short, travel, end, paired, one, crossing, rule, hit)
        branch = int(branches[hit])
        use_short_turn = use_short_turn or (short[hit] and not viable[hit])
        if use_short_turn and status == "committed":
            status = "short_turn"
        angle = self.arcs.pursuit(hit, travel[hit], rule is not None or bool(crossings))
        nearest = int(np.argmin(np.where(immediate, np.abs(steering-angle), np.inf)))
        if use_short_turn or travel[nearest] < .29:
            angle = float(steering[hit])
        if status == "select_branch" and self.arcs.delay[hit] > 0. and abs(angle) < .17:
            status, eligible = "approach_branch", False
        if guarded is not None:
            angle = float(steering[hit])
            use_short_turn = use_short_turn or (guard.special_support and
                              (status == 'align_mouth' or (status=='turning' and one[hit]>=2)))
            if (status=='turning' and guard.side and guard.flow is not None and guard.measured>.035
                    and short[hit] and one[hit]>=2 and travel[hit]>=.32 and abs(angle-self.last)<=.08):
                use_short_turn = True
        if rail_paths is not None and rail_paths[hit]:
            status = 'follow_one_edge'
            angle = float(steering[hit])
            use_short_turn = True
        if guard is not None and abs(angle) <= self.view.max_steer + 1e-12:
            # A computed -0.45000000000000007 must not become a zero packet.
            angle = round(float(angle), 12)
        if guard is None:
            self.last = angle
        if paired[hit] >= 2:
            self.last_boundary = now
        elif not use_short_turn and not crossing[hit] and one[hit] < 3 and not recent_pair:
            return self._hold("one_edge_uncertain", DIRECTIONS[branch])
        self.last = angle
        if status == "no_entry_detour":
            self.detour_branch = branch
        if guarded is not None:
            if guard.accepted(self, now, status, preferred):
                self.junction = Junction()
                self.detour_branch = None
                status = 'exit_confirmed'
        else:
            self.junction.update(now, branch, angle, paired[hit], eligible, track_detour=self.variant in ("clean", "clean_r2", "clean_r3"))
        velocity = min(self.speed, TURN_SPEED) if abs(angle) > .13 or status != "follow" or paired[hit] < 2 else self.speed
        glare_fraction = 0.
        if glare is not None:
            ground_glare = self.view.raster(glare)
            sy, sx = self.arcs.sweep
            ahead = (self.arcs.distance >= .18) & (self.arcs.distance <= min(.54, travel[hit]))
            if ahead.any():
                glare_fraction = float(ground_glare[sy[hit, ahead], sx[hit, ahead]].mean())
        self.diagnostics['path_glare_fraction'] = round(glare_fraction, 3)
        if status == 'follow_one_edge' or removed.get('floor_glare_wide') or glare_fraction >= .18:
            velocity = min(velocity, ONE_EDGE_SPEED)
        if guarded is not None and (status == 'approach_branch' or (status == 'align_mouth' and guard.entry)):
            # Allow for the bridge to hold the last packet until its watchdog.
            if guard.approach_slow:
                velocity = min(velocity,.06)
            velocity = min(velocity, math.floor(1000. * guard.approach_remaining / COMMAND_TIMEOUT_S) / 1000.)
        if guard is not None and self.speed > TURN_SPEED:
            visible_distance = min(travel[hit], travel[nearest])
            criteria = (
                ("non_straight_path", status == "follow" and branch == 0 and immediate[hit] and abs(angle) <= .075),
                ("junction_or_sign", rule is None and not crossings and guard.line is None
                 and not guard.side and not guard.entry and now-self.last_sign_seen >= .75),
                ("insufficient_paired_edges", paired[hit] >= 6 and paired[nearest] >= 6),
                ("insufficient_clearance", visible_distance >= .60),
                ("floor_glare", not (removed.get("floor_glare") or removed.get("floor_glare_wide")
                                     or glare_fraction >= .18)),
            )
            self.diagnostics["_cruise_blockers"] = [label for label, satisfied in criteria if not satisfied]
        if self.variant == "B":
            self.memory = (now, hit, velocity, angle, float(travel[hit]))
        path_end = int(end[hit])+1
        xy = list(zip(self.arcs.x[hit, :path_end:2].tolist(), self.arcs.y[hit, :path_end:2].tolist()))
        return Decision(velocity, angle, DIRECTIONS[branch], status, xy, float(travel[hit]))
