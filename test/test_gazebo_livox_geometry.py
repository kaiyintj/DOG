"""Checks for the geometry acceptance oracle; actual sensors run separately."""

import importlib.util
from pathlib import Path
from types import SimpleNamespace

import numpy as np


spec = importlib.util.spec_from_file_location(
    'livox_geometry_check', Path(__file__).resolve().parents[1]
    / 'scripts/check_gazebo_livox_geometry.py')
geometry = importlib.util.module_from_spec(spec)
spec.loader.exec_module(geometry)


def test_plane_oracle_rejects_short_ranges_and_missing_rays():
    points = geometry.marker_points(2.)
    assert geometry.plane_metrics(points, 2.)['passed']
    short = points * (1 - .1 / np.linalg.norm(points, axis=1))[:, None]
    assert not geometry.plane_metrics(short, 2.)['passed']
    assert not geometry.plane_metrics(points[:4], 2.)['passed']


def test_range_boundary_oracle_requires_no_hit():
    zero = np.zeros((9, 3))
    for distance in (.05, .1, 5., 5.1, None):
        assert geometry.plane_metrics(zero, distance)['passed']
        assert not geometry.plane_metrics(np.tile([1., 0., 0.], (9, 1)), distance)['passed']
        assert not geometry.plane_metrics(np.full((9, 3), np.nan), distance)['passed']
    assert geometry.plane_metrics(np.tile([.11, 0., 0.], (9, 1)), .11)['passed']


def test_projection_oracle_rejects_wrong_extrinsics_and_missing_markers():
    transform = np.array([[0., -1., 0., 0.], [0., 0., -1., .06],
                          [1., 0., 0., -.2], [0., 0., 0., 1.]])
    info = SimpleNamespace(k=[400., 0., 320., 0., 400., 240., 0., 0., 1.],
                           width=640, height=480)
    points = geometry.marker_points(1.)
    camera_points = points @ transform[:3, :3].T + transform[:3, 3]
    pixels = camera_points[:, :2] / camera_points[:, 2, None] * 400 + [320, 240]
    rgb = np.zeros((480, 640, 3), dtype=np.uint8)
    for u, v in np.rint(pixels).astype(int):
        rgb[v-3:v+4, u-3:u+4, 0] = 255
    assert geometry.projection_metrics(points, rgb, info, transform)[0]['passed']
    wrong = transform.copy()
    wrong[1, 3] += .1
    assert not geometry.projection_metrics(points, rgb, info, wrong)[0]['passed']
    rotated = transform.copy()
    rotated[:3, :3] = np.diag([-1., -1., 1.]) @ transform[:3, :3]
    assert not geometry.projection_metrics(points, rgb, info, rotated)[0]['passed']
    short = points * (1 - .1 / np.linalg.norm(points, axis=1))[:, None]
    assert not geometry.projection_metrics(short, rgb, info, transform)[0]['passed']
    assert not geometry.projection_metrics(points, np.zeros_like(rgb), info, transform)[0]['passed']


def test_cloud_reader_respects_rows_padding_and_endianness():
    expected = np.arange(12, dtype=float).reshape(4, 3)
    for endian, big in [('<', False), ('>', True)]:
        records = np.zeros(4, dtype=np.dtype(
            {'names': ['xyz'], 'formats': [(endian + 'f4', (3,))], 'itemsize': 16}))
        records['xyz'] = expected
        rows = np.full((2, 36), 99, dtype=np.uint8)
        rows[:, :32] = records.view(np.uint8).reshape(2, 32)
        message = SimpleNamespace(
            fields=[SimpleNamespace(name=name, offset=i*4) for i, name in enumerate('xyz')],
            is_bigendian=big, data=rows.tobytes(), height=2, width=2,
            row_step=36, point_step=16)
        np.testing.assert_array_equal(geometry.read_cloud(message), expected)
