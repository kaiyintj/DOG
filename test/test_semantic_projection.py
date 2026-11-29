"""OVN camera projection and Livox input parsing checks."""

from types import SimpleNamespace

import numpy as np

from semantic_mapping.runtime.semantic_projection import (
    parse_livox_points, project_points_pinhole, resolve_pointcloud_frame, scale_camera_matrix,
)


def test_projection_helpers_preserve_legacy_integer_pixels_and_scaling():
    camera_matrix = np.asarray([
        [100.0, 0.0, 50.0],
        [0.0, 100.0, 40.0],
        [0.0, 0.0, 1.0],
    ])
    scaled = scale_camera_matrix(camera_matrix, 100, 80, 200, 160)
    np.testing.assert_allclose(
        scaled,
        [[200.0, 0.0, 100.0], [0.0, 200.0, 80.0], [0.0, 0.0, 1.0]],
    )

    points = np.asarray([
        [0.015, 0.015, 1.0],
        [0.0, 0.0, 0.1],
        [1.0, 0.0, 1.0],
    ])
    valid, pixel_u, pixel_v = project_points_pinhole(
        points,
        np.eye(4),
        camera_matrix,
        image_height=80,
        image_width=100,
    )
    np.testing.assert_array_equal(pixel_u, [51, 50, 150])
    np.testing.assert_array_equal(pixel_v, [41, 40, 40])
    np.testing.assert_array_equal(valid, [True, False, False])


def test_livox_points_and_frame_use_ovn_sensor_conventions():
    """Preserve the detector input filtering and frame priority."""
    points = [SimpleNamespace(x=x, y=0.0, z=0.0) for x in (1.0, 0.05, np.nan)]
    np.testing.assert_array_equal(parse_livox_points(SimpleNamespace(points=points)), [[1, 0, 0]])
    assert parse_livox_points(SimpleNamespace(points=[])).shape == (0, 3)
    assert resolve_pointcloud_frame('/mid360_link', 'livox', 'base_link') == 'mid360_link'
    assert resolve_pointcloud_frame('', '/livox', 'base_link') == 'livox'
    assert resolve_pointcloud_frame('', '', '/base_link') == 'base_link'
