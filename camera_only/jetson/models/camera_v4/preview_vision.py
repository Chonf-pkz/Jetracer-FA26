"""Shared camera-only image processing and overlays."""

import cv2
import numpy as np
from camera_preview_runtime_v2.camera_signs import _iou

LABELS = {"straight_only": "Di thang", "turn_left_only": "Re trai", "turn_right_only": "Re phai", "no_entry": "Cam di vao"}


def refine_orange_edge(frame, mask):
    # Use the learned mask as spatial support for the thin paint visible in the image.
    width, height = 320, 192
    small = cv2.resize(frame, (width, height), interpolation=cv2.INTER_AREA)
    blue, green, red = cv2.split(small.astype(np.float32))
    hue = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)[:, :, 0]
    warm = np.minimum(red - green, 1.3 * (red - blue))
    local = warm - cv2.GaussianBlur(warm, (13, 9), 0)
    # Sample near the centre of each original network pixel after the backend upscales the mask.
    frame_h, frame_w = mask.shape
    rows = np.minimum(((np.arange(height) + .5) * frame_h / height).astype(int), frame_h - 1)
    cols = np.minimum(((np.arange(width) + .5) * frame_w / width).astype(int), frame_w - 1)
    support = cv2.dilate(mask[np.ix_(rows, cols)], np.ones((3, 3), np.uint8)) > 0
    paint = ((red - green > 17) & (red - blue > 8) & ((hue < 18) | (hue > 170)) & (local > 4))
    paint[:int(.31 * height)] = False
    return cv2.resize((paint & support).astype(np.uint8), (frame_w, frame_h),
                      interpolation=cv2.INTER_NEAREST)


def read_blue_arrow(frame, box, oblique=False):
    """Check the color inside the face before accepting a blue arrow or red sign."""
    h,w = frame.shape[:2]
    x0,y0,x1,y1 = map(int,box)
    patch = frame[max(0,y0):min(h,y1),max(0,x0):min(w,x1)]
    if min(patch.shape[:2]) < 10:
        return "unclear"
    # Normalize the crop; exclude the sign rim, mounting post, and box corners.
    hsv = cv2.cvtColor(cv2.resize(patch,(48,48)),cv2.COLOR_BGR2HSV)
    yy,xx = np.ogrid[:48,:48]
    core = ((xx-23.5)/18)**2 + ((yy-23.5)/18)**2 <= 1
    hue,sat,val = cv2.split(hsv)
    color = (hue>=90) & (hue<=136)
    field = color & (sat>=48) & (val>=35)
    fraction = float(np.mean(field[core]))
    if fraction < .10:
        return "back"
    if fraction < (.35 if oblique else .38):
        return "unclear"
    # Compare the pale arrow in the upper part to its shaft lower down.
    # Bent and straight arrows have different horizontal spans and shaft positions.
    joined = cv2.morphologyEx(field.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5,5),np.uint8))
    contours = cv2.findContours(joined,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)[-2]
    if not contours:
        return "unreadable"
    min_area = max(22, .2 * max(map(cv2.contourArea, contours)))
    large = [c for c in contours if cv2.contourArea(c) >= min_area]
    if not large:
        return "unreadable"
    contour = np.concatenate(large)
    hull = np.zeros((48,48),np.uint8)
    cv2.fillConvexPoly(hull, cv2.convexHull(contour), 1)
    hull = cv2.erode(hull,np.ones((5,5),np.uint8))
    # Account for a detector box that includes pavement outside the round face.
    bx,by,bw,bh = cv2.boundingRect(contour)
    if min(bw,bh)<15:
        return "unreadable"
    blue_pixels = field & core
    brightness = np.median(val[blue_pixels])
    pale = sat < np.median(sat[blue_pixels]) * .81
    light = val > brightness + 23
    bright = val > brightness + 6
    ink = (hull != 0) & ((pale & bright) | (light & ~color)) & core
    ink = cv2.resize(ink[by:by+bh,bx:bx+bw].astype(np.uint8), (48,48), interpolation=cv2.INTER_NEAREST) != 0
    top = np.where(ink & (yy>=9) & (yy<=21))
    stem = np.where(ink & (yy>=24) & (yy<=34))
    if len(top[1])<10 or len(stem[1])<8:
        return "unreadable"
    shaft = np.median(stem[1])
    low,high = np.percentile(top[1],[7,93])
    delta_left,delta_right = shaft-low, high-shaft
    if shaft >= 28 and delta_left > 7 and delta_left-delta_right > 5:
        observed = "turn_left_only"
    elif shaft <= 22 and delta_right > 7 and delta_right-delta_left > 5:
        observed = "turn_right_only"
    elif 18 <= shaft <= 29 and abs(delta_right-delta_left) <= 3 and max(delta_left,delta_right) <= 6:
        observed = "straight_only"
    else:
        return "unreadable"
    return observed


def review_arrow_boxes(frame, signs, oblique=False):
    kept = []
    for hit in sorted(signs, key=lambda item: item["score"], reverse=True):
        if any(_iou(hit["bbox"], other["bbox"]) > .60 for other in kept):
            continue
        if hit["class"] == "no_entry":
            kept.append(hit)
            continue
        face = read_blue_arrow(frame, hit["bbox"])
        x0, y0, x1, y1 = hit["bbox"]
        if (oblique and face == "unclear" and hit["class"] == "straight_only"
                and .36 <= hit["score"] < .56 and x1-x0 <= .65*(y1-y0)):
            # A narrow, oblique view can lose blue pixels at the sides of
            # the original detector box. Still require a clear bent shape.
            bent = read_blue_arrow(frame, hit["bbox"], oblique=True)
            if bent in ("turn_left_only", "turn_right_only"):
                face = bent
        if face == "back" and hit["score"] < .50:
            continue
        if (face == "unreadable" and hit["class"] == "straight_only" and hit["score"] < .45
                and x1-x0 < .53*(y1-y0)):
            continue
        # A straight prediction can be corrected at moderate confidence
        # when the arrow stem is clearly offset and the bend is visible.
        can_correct = hit["score"] < (.56 if hit["class"] == "straight_only" else .50)
        if (oblique and hit["class"] == "straight_only"
                and face in ("turn_left_only","turn_right_only")):
            # Require the bend and offset shaft to survive modest box padding
            # before overriding a high-confidence straight prediction.
            pad_x = (x1-x0)*.08
            pad_y = (y1-y0)*.08
            expanded = (x0-pad_x,y0-pad_y,x1+pad_x,y1+pad_y)
            can_correct |= read_blue_arrow(frame,expanded,oblique=True) == face
        if face in LABELS and face != hit["class"] and can_correct:
            hit = dict(hit, **{"class": face, "source": "arrow"})
        kept.append(hit)
    return kept


def has_no_entry_bar(frame, bbox):
    # Look for one bright strip with red areas on both sides. The relative
    # measures accommodate the camera's pink cast and avoid isolated glare.
    x0, y0, x1, y1 = (int(round(x)) for x in bbox)
    height, width = frame.shape[:2]
    x0, x1 = max(0, x0), min(width, x1)
    y0, y1 = max(0, y0), min(height, y1)
    if x1-x0 < 8 or y1-y0 < 8:
        return False
    face = frame[y0:y1, x0:x1]
    face = cv2.resize(face, (48, 48), interpolation=cv2.INTER_LINEAR)
    blue, green, red = cv2.split(face.astype(np.int16))
    gray = cv2.cvtColor(face, cv2.COLOR_BGR2GRAY).astype(np.int16)
    warm = np.minimum(red - green, red - blue)
    red_paint = (red - green > 40) & (red - blue > 29)
    cols = np.arange(9, 39)
    centers = np.arange(18, 31)
    for slope in (-.26, -.16, -.08, 0., .08, .16, .26):
        bar = centers[:, None] + np.rint(slope * (cols - 23.5)).astype(int)
        upper, lower = bar - 8, bar + 8
        light = gray[bar, cols] - np.maximum(gray[upper, cols], gray[lower, cols])
        color = np.minimum(warm[upper, cols], warm[lower, cols]) - warm[bar, cols]
        stripe = ((light > 17) & (color > 19)).mean(axis=1)
        red_above = red_paint[upper, cols].mean(axis=1)
        red_below = red_paint[lower, cols].mean(axis=1)
        if np.any((stripe >= .73) & (red_above >= .73) & (red_below >= .73)):
            return True
    return False


def add_no_entry_candidates(frame, signs):
    # The saved model has few no-entry examples. Check the red disk and white bar
    # separately and show the source in the overlay.
    frame_h, frame_w = frame.shape[:2]
    width, height = 400, 300
    small = cv2.resize(frame, (width, height), interpolation=cv2.INTER_AREA)
    blue, green, red = cv2.split(small.astype(np.int16))
    chroma = np.minimum(red - green, red - blue).astype(np.float32)
    color = ((red - green > 52) & (red - blue > 52 * .63) & (red > 74)).astype(np.uint8)
    color[:int(.31 * height)] = 0
    color[int(.74 * height):] = 0
    gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
    for size in (3, 5, 9, 13):
        joined = cv2.morphologyEx(color, cv2.MORPH_CLOSE, np.ones((size, 3), np.uint8))
        _, _, regions, _ = cv2.connectedComponentsWithStats(joined)
        for region in regions[1:]:
            # Use Python integers for slicing even with older NumPy scalars.
            x, y, w, h, count = map(int, region)
            if not (5 <= w <= 78 and 8 <= h <= 97 and .33 <= w / h <= 1.2
                    and count >= .41 * w * h):
                continue
            left, right = round(.22 * w), max(round(.22 * w) + 2, round(.78 * w))
            warmth = chroma[y:y+h, x+left:x+right]
            light = gray[y:y+h, x+left:x+right]
            warm_rows = np.median(warmth, axis=1)
            light_rows = np.median(light, axis=1)
            first, last = round(.3 * h), round(.7 * h) + 1
            bar = first + int(np.argmin(warm_rows[first:last]))
            top, bottom = max(1, round(.12 * h)), min(h - 1, round(.90 * h))
            if bar <= top or bar + 1 >= bottom:
                continue
            contrast = min(np.median(warm_rows[top:bar]),
                           np.median(warm_rows[bar+1:bottom])) - warm_rows[bar]
            glow = light_rows[bar] - max(np.median(light_rows[top:bar]),
                                         np.median(light_rows[bar+1:bottom]))
            pale = np.mean((warmth[bar] < 20) & (light[bar] > 85))
            if contrast < 33 or glow < 21 or pale < .5:
                continue
            bbox = [x * frame_w / width, y * frame_h / height,
                    (x + w) * frame_w / width, (y + h) * frame_h / height]
            if any(entry['class'] == 'no_entry' and _iou(bbox, entry['bbox']) > .4 for entry in signs):
                continue
            if not has_no_entry_bar(frame, bbox):
                continue
            # A confirmed red disk with a white bar can resolve a conflicting
            # model arrow on the same face. Preserve nearby, separate signs.
            same_face = [entry for entry in signs if _iou(bbox, entry['bbox']) > .60]
            if any(entry.get('source') == 'arrow' for entry in same_face):
                continue
            if any(.4 < _iou(bbox, entry['bbox']) <= .60 for entry in signs):
                continue
            signs[:] = [entry for entry in signs if _iou(bbox, entry['bbox']) <= .60]
            signs.append({"class": "no_entry", "bbox": bbox, "source": "color"})
    return signs


def draw_preview(frame, mask, signs):
    image = frame.copy()
    height, width = mask.shape
    paint = mask != 0
    image[paint] = cv2.addWeighted(
        frame, 0.35, np.full_like(frame, (55, 235, 65)), 0.65, 0,
    )[paint]
    for sign in signs:
        x0, y0, x1, y1 = [int(value) for value in sign["bbox"]]
        if min(x1 - x0, y1 - y0) < 8:
            continue
        cv2.rectangle(image, (x0, y0), (x1, y1), (45, 225, 255), 2)
        label = LABELS.get(sign["class"], sign["class"])
        source = sign.get("source")
        if source == "color":
            name = "{} | mau".format(label)
        elif source == "arrow":
            name = "{} | mui ten".format(label)
        else:
            name = "{} {:.0%}".format(label, sign["score"])
        text_size, _ = cv2.getTextSize(name, cv2.FONT_HERSHEY_SIMPLEX, 0.48, 1)
        text_x = min(x0, max(0, width - text_size[0] - 7))
        text_y = y0 - 5 if y0 >= 20 else min(height - 5, y1 + 16)
        cv2.rectangle(image, (text_x, text_y - 14), (text_x + text_size[0] + 6, text_y + 3), (25, 25, 25), -1)
        cv2.putText(image, name, (text_x + 2, text_y), cv2.FONT_HERSHEY_SIMPLEX,
                    0.48, (45, 225, 255), 1, cv2.LINE_AA)
    return image



def draw_path(image, frame, view, decision, marks=None):
    if marks:
        for x, y in marks:
            center = (int(x * frame.shape[1]), int(y * frame.shape[0]))
            cv2.drawMarker(image, center, (0, 240, 255), cv2.MARKER_CROSS, 16, 2)
    if decision.path:
        points = np.rint(view.pixel(decision.path, frame.shape)).astype(np.int32)
        cv2.polylines(image, [points], False, (255, 215, 35), 3, cv2.LINE_AA)
        cv2.circle(image, tuple(points[-1]), 4, (255, 215, 35), -1)
    return image
