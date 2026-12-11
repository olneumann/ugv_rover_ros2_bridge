from ugv_rover_autonomy.detect import suppress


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
