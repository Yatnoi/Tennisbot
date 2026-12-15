"""Color and shape based tennis ball candidate extraction."""
from dataclasses import dataclass
import math
import cv2
import numpy as np


@dataclass(frozen=True)
class Candidate:
    x: float
    y: float
    width: float
    height: float
    score: float


def detect(bgr, lower=(22, 75, 80), upper=(85, 255, 255), min_diameter=6.,
           min_circularity=.60, min_fill=.60, min_aspect=.65, min_solidity=.5,
           horizon_y=None, horizon_tolerance_px=30.):
    """Return full-frame candidates; score is shape quality, not probability.

    Shape is judged on the blob's convex hull, so a ball with a shadowed side
    or a logo cut out of the mask still counts as round. Solidity (blob area /
    hull area) rejects blobs that are mostly holes.

    Ground check (when horizon_y is given): with the camera about 10 cm up, a
    ball on the floor has its centre about one ball-diameter below the
    horizon row. Blobs far off that (sky, walls, tape fragments) are rejected.
    """
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array(lower, np.uint8), np.array(upper, np.uint8))
    # Close small gaps without eroding distant balls.
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE,
                            cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3)))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    h, w = mask.shape
    result = []
    for c in contours:
        x, y, bw, bh = cv2.boundingRect(c)
        if bh > 1.15 * bw:
            # Taller than wide: likely the ball plus its reflection on a shiny floor.
            # The ball is the top part, about as tall as the blob is wide.
            top = c[c[:, 0, 1] <= y + bw]
            if len(top) >= 3:
                c = top
        hull = cv2.convexHull(c)
        area = cv2.contourArea(hull)
        perimeter = cv2.arcLength(hull, True)
        if perimeter <= 0 or area <= 0:
            continue
        x, y, bw, bh = cv2.boundingRect(hull)
        if x <= 0 or y <= 0 or x + bw >= w or y + bh >= h:
            continue
        if min(bw, bh) < min_diameter:
            continue
        if horizon_y is not None:
            diameter = max(bw, bh)
            drop = y + bh / 2 - horizon_y
            if abs(drop - diameter) > diameter / 2 + horizon_tolerance_px:
                continue
        # Share of the hull that is ball-coloured (holes and bites lower it).
        inside = np.zeros((bh, bw), np.uint8)
        cv2.drawContours(inside, [hull - (x, y)], -1, 255, -1)
        solidity = cv2.countNonZero(cv2.bitwise_and(inside, mask[y:y + bh, x:x + bw])) / area
        circularity = min(1., 4 * math.pi * area / perimeter**2)
        aspect = min(bw, bh) / max(bw, bh)
        fill = area / (bw * bh)
        if (circularity < min_circularity or aspect < min_aspect or fill < min_fill
                or solidity < min_solidity):
            continue
        score = (circularity + aspect + min(1., fill / .7854)) / 3
        result.append(Candidate(x + (bw - 1) / 2, y + (bh - 1) / 2, float(bw), float(bh), score))
    return sorted(result, key=lambda c: (-c.score, c.x, c.y))
