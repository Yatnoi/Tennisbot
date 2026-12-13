"""Sphere center from calibrated edge rays, in optical coordinates."""
import math

import cv2
import numpy as np


def sphere_center(ball, k, distortion, model='plumb_bob', diameter=.067):
    """Return (x, y, z) of the ball center in the camera optical frame, in metres.

    Range comes from the angle the ball's width and height subtend.
    """
    k = np.asarray(k, dtype=float).reshape(3, 3)
    d = np.asarray(distortion, dtype=float)
    if not np.isfinite(k).all() or not np.isfinite(d).all() or min(k[0, 0], k[1, 1]) <= 0:
        raise ValueError('Uncalibrated camera')
    if model not in ('plumb_bob', 'rational_polynomial'):
        raise ValueError('Unsupported distortion model')

    # Rays through the left, right, top and bottom edge of the ball.
    x, y, w, h = ball.x, ball.y, ball.width, ball.height
    edges = np.array([[x - w / 2, y], [x + w / 2, y], [x, y - h / 2], [x, y + h / 2]],
                     dtype=float).reshape(-1, 1, 2)
    xy = cv2.undistortPoints(edges, k, d if d.size else None).reshape(-1, 2)
    rays = np.column_stack((xy, np.ones(4)))
    rays /= np.linalg.norm(rays, axis=1)[:, None]

    # Half-angle subtended horizontally and vertically.
    angles = [math.acos(float(np.clip(np.dot(rays[i], rays[j]), -1, 1))) / 2
              for i, j in ((0, 1), (2, 3))]
    if min(angles) <= 0 or max(angles) / min(angles) > 1.5:
        raise ValueError('Inconsistent angular diameter')

    direction = rays.mean(axis=0)
    direction /= np.linalg.norm(direction)
    distance = diameter / 2 / math.sin(sum(angles) / 2)
    return tuple(float(v) for v in distance * direction)
