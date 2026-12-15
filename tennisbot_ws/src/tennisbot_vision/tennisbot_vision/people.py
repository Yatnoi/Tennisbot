"""Person detection with a YOLO ONNX model (COCO classes, person = 0)."""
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
        return decode(output, scale, offset, min_score)
