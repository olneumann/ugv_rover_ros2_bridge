"""People in a BGR frame.

MobileNet-SSD is the same person class ``ugv_rpi`` ``cv_ctrl`` uses, so a
person cropped by the frame still gets a box. OpenCV HOG is the fallback
when that model is not next to this file. HOG only matches a full pedestrian.
"""

import os

PERSON_CLASS = 15
CONFIDENCE = 0.4


def model_paths(root=None):
    """Prototxt and caffemodel shipped beside this module."""
    folder = root or os.path.join(os.path.dirname(__file__), "models")
    return (
        os.path.join(folder, "deploy.prototxt"),
        os.path.join(folder, "mobilenet_iter_73000.caffemodel"),
    )


def suppress(boxes, iou_limit=0.4):
    """Drop a weaker box that covers the same person."""
    ordered = sorted(boxes, key=lambda box: box.get("score", 0.0), reverse=True)
    kept = []
    for box in ordered:
        if any(_iou(box, other) > iou_limit for other in kept):
            continue
        kept.append(box)
    return kept


def boxes_from_ssd(detections, width, height, confidence=CONFIDENCE):
    """Person rows from one MobileNet-SSD forward, in picture pixels."""
    width = int(width)
    height = int(height)
    if detections is None or width < 1 or height < 1:
        return []
    boxes = []
    for i in range(int(detections.shape[2])):
        score = float(detections[0, 0, i, 2])
        if score < confidence:
            continue
        if int(detections[0, 0, i, 1]) != PERSON_CLASS:
            continue
        left, top, right, bottom = _edges(detections[0, 0, i, 3:7], width, height)
        box_w = right - left
        box_h = bottom - top
        if box_w < 8 or box_h < 8:
            continue
        boxes.append(
            {"x": left, "y": top, "w": box_w, "h": box_h, "score": score}
        )
    return suppress(boxes)


def _edges(raw, width, height):
    x0, y0, x1, y1 = (float(value) for value in raw)
    left = _clamp(int(round(x0 * width)), 0, width - 1)
    top = _clamp(int(round(y0 * height)), 0, height - 1)
    right = _clamp(int(round(x1 * width)), 0, width)
    bottom = _clamp(int(round(y1 * height)), 0, height)
    return left, top, right, bottom


def _clamp(value, low, high):
    return max(low, min(high, value))


def _iou(left, right):
    ax0, ay0 = left["x"], left["y"]
    ax1, ay1 = ax0 + left["w"], ay0 + left["h"]
    bx0, by0 = right["x"], right["y"]
    bx1, by1 = bx0 + right["w"], by0 + right["h"]
    ix0, iy0 = max(ax0, bx0), max(ay0, by0)
    ix1, iy1 = min(ax1, bx1), min(ay1, by1)
    if ix1 <= ix0 or iy1 <= iy0:
        return 0.0
    inter = (ix1 - ix0) * (iy1 - iy0)
    union = left["w"] * left["h"] + right["w"] * right["h"] - inter
    if union <= 0:
        return 0.0
    return inter / union


def _score(weight):
    """HOG returns a one-element array. float() on that throws on NumPy 2."""
    try:
        return float(weight)
    except TypeError:
        return float(weight.ravel()[0])


class PeopleDetector:
    """Person boxes. SSD when the model files are present, otherwise HOG."""

    def __init__(self):
        import cv2

        self._cv2 = cv2
        self._net = None
        self._hog = None
        proto, weights = model_paths()
        if os.path.isfile(proto) and os.path.isfile(weights):
            self._net = cv2.dnn.readNetFromCaffe(proto, weights)
            self.backend = "ssd"
        else:
            self._hog = _hog(cv2)
            self.backend = "hog"

    def detect(self, frame):
        if frame is None or getattr(frame, "size", 0) == 0:
            return []
        if self._net is not None:
            return self._ssd(frame)
        return self._hog_detect(frame)

    def _ssd(self, frame):
        """Same blob as cv_ctrl.cv_detect_objects, person class only."""
        height, width = frame.shape[:2]
        image = self._cv2.cvtColor(frame, self._cv2.COLOR_BGR2RGB)
        blob = self._cv2.dnn.blobFromImage(
            self._cv2.resize(image, (300, 300)),
            0.007843,
            (300, 300),
            127.5,
        )
        self._net.setInput(blob)
        return boxes_from_ssd(self._net.forward(), width, height)

    def _hog_detect(self, frame):
        height, width = frame.shape[:2]
        target = 480 if width > 480 else width
        scale = target / float(width)
        small = frame
        if scale != 1.0:
            small = self._cv2.resize(
                frame,
                (target, max(1, int(round(height * scale)))),
                interpolation=self._cv2.INTER_AREA,
            )
        rects, weights = self._hog.detectMultiScale(
            small,
            winStride=(8, 8),
            padding=(8, 8),
            scale=1.05,
            finalThreshold=0,
        )
        boxes = []
        for (x, y, w, h), weight in zip(rects, weights):
            score = _score(weight)
            if score < 0.2 or w < 8 or h < 8:
                continue
            boxes.append(
                {
                    "x": int(round(x / scale)),
                    "y": int(round(y / scale)),
                    "w": int(round(w / scale)),
                    "h": int(round(h / scale)),
                    "score": score,
                }
            )
        return suppress(boxes)


def _hog(cv2):
    hog = cv2.HOGDescriptor()
    hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
    return hog
