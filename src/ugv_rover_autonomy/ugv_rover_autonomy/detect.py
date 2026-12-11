"""People in a BGR frame. OpenCV's HOG detector is the one that ships with the image."""


def suppress(boxes, iou_limit=0.4):
    """Drop a weaker box that covers the same person."""
    ordered = sorted(boxes, key=lambda box: box.get("score", 0.0), reverse=True)
    kept = []
    for box in ordered:
        if any(_iou(box, other) > iou_limit for other in kept):
            continue
        kept.append(box)
    return kept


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


class PeopleDetector:
    """HOG people. The frame is narrowed to 320 px so a Pi can keep up."""

    def __init__(self):
        import cv2

        self._cv2 = cv2
        hog = cv2.HOGDescriptor()
        hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
        self._hog = hog

    def detect(self, frame):
        if frame is None:
            return []
        height, width = frame.shape[:2]
        target = 320 if width > 320 else width
        scale = target / float(width)
        small = frame
        if scale != 1.0:
            small = self._cv2.resize(
                frame,
                (target, max(1, int(round(height * scale)))),
                interpolation=self._cv2.INTER_AREA,
            )
        rects, weights = self._hog.detectMultiScale(
            small, winStride=(8, 8), padding=(8, 8), scale=1.05
        )
        boxes = []
        for (x, y, w, h), weight in zip(rects, weights):
            if float(weight) < 0.2 or w < 8 or h < 8:
                continue
            boxes.append(
                {
                    "x": int(round(x / scale)),
                    "y": int(round(y / scale)),
                    "w": int(round(w / scale)),
                    "h": int(round(h / scale)),
                    "score": float(weight),
                }
            )
        return suppress(boxes)
