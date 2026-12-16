"""Recognise simple body gestures from YOLO pose keypoints.

Plain rules on keypoint positions, scaled by the person's own size so they work
near or far. Image y grows downward, so "above" means a smaller y. Left and right
are the person's own sides (their left appears on the image's right when they
face the camera).
"""
import math

NOSE, L_SHOULDER, R_SHOULDER, L_ELBOW, R_ELBOW, L_WRIST, R_WRIST, L_HIP, R_HIP = (
    0, 5, 6, 7, 8, 9, 10, 11, 12)

GESTURES = ('both_up', 'left_up', 'right_up', 'arms_out', 'x_overhead')


def gestures(points, min_conf=.5):
    """Return the set of gestures this person is making (empty if unsure).

    points: (17, 3) array of x, y, confidence in COCO keypoint order.
    """
    def ok(*ids):
        return all(points[i, 2] >= min_conf for i in ids)

    def x(i):
        return float(points[i, 0])

    def y(i):
        return float(points[i, 1])

    if not ok(L_SHOULDER, R_SHOULDER):
        return set()
    shoulder_y = (y(L_SHOULDER) + y(R_SHOULDER)) / 2
    # Body scale: shoulder width, or a share of the torso when the person stands side-on.
    unit = abs(x(L_SHOULDER) - x(R_SHOULDER))
    if ok(L_HIP, R_HIP):
        unit = max(unit, .4 * ((y(L_HIP) + y(R_HIP)) / 2 - shoulder_y))
    if unit < 4:
        return set()        # too small to judge
    # Top of the head: the nose if visible, else a bit above the shoulders.
    head_y = y(NOSE) if ok(NOSE) else shoulder_y - .6 * unit

    def above_head(wrist):
        return ok(wrist) and y(wrist) < head_y - .2 * unit

    found = set()
    left, right = above_head(L_WRIST), above_head(R_WRIST)
    if left and right:
        found.add('both_up')
        # Wrists crossed: the person's left wrist is on their right side.
        facing = x(L_SHOULDER) > x(R_SHOULDER)       # True when facing the camera
        crossed = (x(L_WRIST) < x(R_WRIST)) if facing else (x(L_WRIST) > x(R_WRIST))
        if crossed:
            found.add('x_overhead')
    elif left:
        found.add('left_up')
    elif right:
        found.add('right_up')

    if ok(L_WRIST, R_WRIST, L_ELBOW, R_ELBOW):
        level = all(abs(y(i) - shoulder_y) < .6 * unit
                    for i in (L_WRIST, R_WRIST, L_ELBOW, R_ELBOW))
        span = abs(x(L_WRIST) - x(R_WRIST))
        if level and span > 3. * unit:
            found.add('arms_out')
    return found


def distance_m(candidate, points, focal_px, height_m=1.7, torso_m=.5, min_conf=.5):
    """Rough distance to a person: from torso length if visible, else the box height.

    The torso (shoulders to hips) is used first because the box shrinks when feet
    are out of view or arms are raised (which makes the box taller).
    """
    if all(points[i, 2] >= min_conf for i in (L_SHOULDER, R_SHOULDER, L_HIP, R_HIP)):
        torso_px = ((points[L_HIP, 1] + points[R_HIP, 1])
                    - (points[L_SHOULDER, 1] + points[R_SHOULDER, 1])) / 2
        if torso_px > 3:
            return focal_px * torso_m / torso_px
    return focal_px * height_m / max(candidate.height, 1.)


def bearing_deg(candidate, image_width, focal_px):
    """Direction to the person, degrees left (+) or right (-) of straight ahead."""
    return math.degrees(math.atan2(image_width / 2 - candidate.x, focal_px))
