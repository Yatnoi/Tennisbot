"""Person detection with a YOLO ONNX model (COCO classes, person = 0).

Also reads YOLO pose models (yolo11n-pose), which add 17 body keypoints per person.
"""
import cv2
import numpy as np

from .detector import Candidate

PERSON = 0


def letterbox(bgr, size):
    """Scale the image to fit a size x size square, padding the rest with grey.

    Returns the padded image, the scale and the (x, y) padding offset.
    """
    h, w = bgr.shape[:2]
    scale = size / max(h, w)
    nw, nh = round(w * scale), round(h * scale)
    out = np.full((size, size, 3), 114, np.uint8)
    x0, y0 = (size - nw) // 2, (size - nh) // 2
    out[y0:y0 + nh, x0:x0 + nw] = cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_AREA)
    return out, scale, (x0, y0)


def decode(output, scale, offset, min_score=.4, iou=.5, cls=PERSON):
    """Turn raw YOLO output (1, 4 + classes, anchors) into full-frame candidates."""
    rows = output[0].T
    scores = rows[:, 4 + cls]
    keep = scores >= min_score
    rows, scores = rows[keep], scores[keep]
    if not len(rows):
        return []
    boxes = []
    for cx, cy, bw, bh in rows[:, :4]:
        boxes.append([(cx - bw / 2 - offset[0]) / scale, (cy - bh / 2 - offset[1]) / scale,
                      bw / scale, bh / scale])
    picked = cv2.dnn.NMSBoxes(boxes, scores.tolist(), min_score, iou)
    result = []
    for i in np.array(picked).flatten():
        x, y, bw, bh = boxes[i]
        result.append(Candidate(x + bw / 2, y + bh / 2, bw, bh, float(scores[i])))
    return sorted(result, key=lambda c: -c.score)


def decode_pose(output, scale, offset, min_score=.4, iou=.5):
    """Raw YOLO pose output (1, 5 + 17 * 3, anchors) -> [(Candidate, keypoints)].

    keypoints is a (17, 3) array of x, y (full-frame pixels) and confidence, in COCO
    order: nose, eyes, ears, shoulders, elbows, wrists, hips, knees, ankles (left first).
    """
    rows = output[0].T
    scores = rows[:, 4]
    keep = scores >= min_score
    rows, scores = rows[keep], scores[keep]
    if not len(rows):
        return []
    boxes = [[(cx - bw / 2 - offset[0]) / scale, (cy - bh / 2 - offset[1]) / scale,
              bw / scale, bh / scale] for cx, cy, bw, bh in rows[:, :4]]
    picked = cv2.dnn.NMSBoxes(boxes, scores.tolist(), min_score, iou)
    result = []
    for i in np.array(picked).flatten():
        x, y, bw, bh = boxes[i]
        points = rows[i, 5:].reshape(17, 3).copy()
        points[:, 0] = (points[:, 0] - offset[0]) / scale
        points[:, 1] = (points[:, 1] - offset[1]) / scale
        result.append((Candidate(x + bw / 2, y + bh / 2, bw, bh, float(scores[i])), points))
    return sorted(result, key=lambda r: -r[0].score)


class PersonDetector:
    def __init__(self, model_path, threads=2):
        try:
            import onnxruntime
        except ImportError as exc:
            raise ImportError(
                'onnxruntime not found. Add ~/.local/tennisbot_py to PYTHONPATH '
                '(see README, "People detection").') from exc
        options = onnxruntime.SessionOptions()
        options.intra_op_num_threads = threads
        options.inter_op_num_threads = 1
        self.session = onnxruntime.InferenceSession(
            model_path, options, providers=['CPUExecutionProvider'])
        self.input = self.session.get_inputs()[0]
        self.size = self.input.shape[2]

    def detect(self, bgr, min_score=.4):
        image, scale, offset = letterbox(bgr, self.size)
        blob = cv2.dnn.blobFromImage(image, 1 / 255, swapRB=True)
        output = self.session.run(None, {self.input.name: blob})[0]
        if output.shape[1] == 5 + 17 * 3:       # pose model: keep only the boxes
            return [c for c, _ in decode_pose(output, scale, offset, min_score)]
        return decode(output, scale, offset, min_score)

    def detect_pose(self, bgr, min_score=.4):
        """People with keypoints; needs a pose model. Returns [(Candidate, keypoints)]."""
        image, scale, offset = letterbox(bgr, self.size)
        blob = cv2.dnn.blobFromImage(image, 1 / 255, swapRB=True)
        output = self.session.run(None, {self.input.name: blob})[0]
        if output.shape[1] != 5 + 17 * 3:
            raise ValueError('detect_pose needs a pose model (e.g. yolo11n-pose)')
        return decode_pose(output, scale, offset, min_score)
