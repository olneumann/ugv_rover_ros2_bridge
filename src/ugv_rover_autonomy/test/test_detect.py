import os

from ugv_rover_autonomy.detect import boxes_from_ssd, model_paths, suppress


def test_the_entrypoint_does_not_abort_ros_setup():
    path = os.path.join(
        os.path.dirname(__file__), "..", "..", "..", "docker", "autonomy-entrypoint.sh"
    )
    lines = []
    for line in open(path, encoding="utf-8"):
        code = line.split("#", 1)[0].strip()
        if code:
            lines.append(code)
    text = "\n".join(lines)
    assert "set -u" not in text
    assert "set -eu" not in text
    assert any("setup.sh" in line for line in lines)


def test_the_person_model_is_shipped_with_the_package():
    proto, weights = model_paths()
    assert os.path.isfile(proto)
    assert os.path.isfile(weights)
    assert os.path.getsize(weights) > 1_000_000


def test_ssd_keeps_a_person_and_drops_other_classes():
    try:
        import numpy as np
    except ImportError:
        return
    detections = np.zeros((1, 1, 3, 7), np.float32)
    detections[0, 0, 0] = [0, 15, 0.1, 0.1, 0.1, 0.4, 0.5]
    detections[0, 0, 1] = [0, 15, 0.82, 0.1, 0.2, 0.5, 0.9]
    detections[0, 0, 2] = [0, 7, 0.95, 0.0, 0.0, 0.3, 0.4]
    boxes = boxes_from_ssd(detections, 640, 480)
    assert len(boxes) == 1
    row = detections[0, 0, 1]
    x0, y0, x1, y1 = (float(value) for value in row[3:7])
    assert abs(boxes[0]["score"] - float(row[2])) < 1e-6
    assert boxes[0]["x"] == int(round(x0 * 640))
    assert boxes[0]["y"] == int(round(y0 * 480))
    assert boxes[0]["w"] == int(round(x1 * 640)) - boxes[0]["x"]
    assert boxes[0]["h"] == int(round(y1 * 480)) - boxes[0]["y"]


def test_overlapping_boxes_keep_the_stronger_one():
    boxes = [
        {"x": 10, "y": 10, "w": 40, "h": 80, "score": 0.4},
        {"x": 12, "y": 12, "w": 40, "h": 80, "score": 0.9},
        {"x": 200, "y": 10, "w": 30, "h": 60, "score": 0.5},
    ]
    kept = suppress(boxes)
    assert len(kept) == 2
    assert kept[0]["score"] == 0.9
    assert kept[1]["x"] == 200
