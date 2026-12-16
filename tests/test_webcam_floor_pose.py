import math

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
pytest.importorskip("scipy")

from scripts.webcam_floor_pose import FloorTracker, along_edge, transform


def test_reference_edge_sets_origin_and_positive_x():
    homography = np.diag([0.002, -0.002, 1.0])
    edge = [[100, 100], [100, 200]]
    np.testing.assert_allclose(transform(edge, along_edge(homography, edge)), [[0, 0], [0.2, 0]],
                               atol=1e-8)


def test_tracks_rigid_turn_inside_polygon_despite_background_motion():
    rng = np.random.default_rng(42)
    opening = rng.integers(25, 235, (200, 200), dtype=np.uint8)
    patch = cv2.GaussianBlur(opening[60:140, 60:140], (5, 5), 1.0)
    opening[60:140, 60:140] = patch
    homography = np.diag([0.001, -0.001, 1.0])
    polygon = np.array([[68, 68], [132, 68], [132, 132], [68, 132]])
    tracker = FloorTracker(opening, polygon, homography)
    for angle in (2, 4, 6, 8, 10, 12):
        image = rng.integers(25, 235, opening.shape, dtype=np.uint8)
        rotated = cv2.warpAffine(patch, cv2.getRotationMatrix2D((40, 40), angle, 1.0), (80, 80),
                                 borderMode=cv2.BORDER_REFLECT)
        image[60:140, 60:140] = rotated
        pose = tracker.step(image)
        assert pose["valid"]
    assert pose["relative_yaw_deg"] == pytest.approx(12, abs=1.0)
    assert pose["anchor_error"] is not None
    assert math.hypot(pose["x_m"] - 0.1, pose["y_m"] + 0.1) < 0.003
