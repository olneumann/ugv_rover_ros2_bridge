from ugv_rover_camera.overlay import boxes_overlay


def test_the_locked_person_is_drawn_on_the_full_frame():
    assert boxes_overlay((480, 640, 3), None) is None
    assert boxes_overlay((480, 640, 3), {"persons": []}) is None
    try:
        import numpy  # noqa: F401
    except ImportError:
        return
    overlay = boxes_overlay(
        (480, 640, 3),
        {
            "width": 320,
            "height": 240,
            "locked": 2,
            "persons": [
                {"id": 2, "x": 10, "y": 20, "w": 30, "h": 40},
                {"id": 5, "x": 100, "y": 20, "w": 20, "h": 20},
            ],
        },
    )
    assert overlay is not None
    assert overlay.shape == (480, 640, 3)
    assert int(overlay[40, 20, 1]) > 200
    assert overlay.sum() > 0
    assert boxes_overlay((480, 640, 3), {"persons": []}) is None
