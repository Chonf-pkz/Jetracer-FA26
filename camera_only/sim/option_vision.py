"""Image features for the 160 x 90 RGB simulator. Not a real-vehicle driver."""
import cv2
import numpy as np


def lamp(rgb):
    # Right-hand lamp facing the car, above the circular mandatory signs.
    r, g, b = rgb[:40, 80:].astype(np.int16).transpose(2, 0, 1)
    if np.count_nonzero((r > 170) & (r > 8*g) & (r > 8*b)) >= 5:
        return 'red'
    if np.count_nonzero((g > 150) & (g > 2*r) & (g > 4*b)) >= 5:
        return 'green'
    return None


def classify(rgb):
    r, g, b = rgb.astype(np.int16).transpose(2, 0, 1)
    blue = (b > 95) & (2*b > 3*g) & (g > r+24)
    y, x = np.where(blue)
    if len(x) < 25:
        # A visible red border along one side distinguishes the two outer curves.
        red = (r > 115) & (r > 1.6*g) & (r > 1.6*b)
        red[:35] = False
        if lamp(rgb) or np.count_nonzero(red) < 50:
            return 'stop', None
        return ('outer_left' if red[:, 80:].sum() > red[:, :80].sum() else 'outer_right'), None
    # Use the lower arrow stem, even when the arrowhead touches the image edge.
    size = int(y.max()-y.min()+1)
    width = x.max()-x.min()+1
    if size < 9 or width < size*.55:
        return 'stop', None
    cy = (y.max()+y.min())/2
    cx = x.min() + (max(width,size) - 1)/2 if x.max()==159 else (x.min()+x.max())/2
    v, u = np.ogrid[:90,:160]
    stem = ((v >= cy) & (v < cy+.26*size) & (abs(u-cx)<.35*size)
            & (g>130) & (abs(g-r)<50))
    if not stem.any():
        return 'stop', None
    offset = (np.where(stem)[1].mean() - cx)/size
    return ('left' if offset > .085 else 'right' if offset < -.085 else 'straight'), float(offset)
