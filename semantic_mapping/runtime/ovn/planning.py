"""Costmap frontier and final approach selection for the OVN prototype."""

from dataclasses import dataclass
import math

import numpy as np
from scipy import ndimage
from scipy.spatial.transform import Rotation

from .verification import IMAGE_SIZE, aabb_corners, camera_pixels

FREE, INSCRIBED, LETHAL, UNKNOWN = 0, 253, 254, 255
ADJACENT = np.ones((3, 3), dtype=bool)
APPROACH_SURFACE_LIMIT = .75


@dataclass
class Grid:
    costs: np.ndarray
    origin: np.ndarray
    resolution: float

    def xy(self, cell):
        return self.origin + (np.asarray(cell)[..., ::-1] + .5) * self.resolution

    def cell(self, xy):
        return tuple(np.floor((xy - self.origin) / self.resolution).astype(int)[::-1])

    def cost(self, cell):
        y, x = cell
        if 0 <= y < self.costs.shape[0] and 0 <= x < self.costs.shape[1]:
            return self.costs[cell]
        return UNKNOWN


def reachable_cells(grid, robot):
    """Return cells connected to a robot whose current cell permits motion."""
    start = grid.cell(robot)
    if grid.cost(start) >= LETHAL:
        return None
    connected = grid.costs < INSCRIBED
    connected[start] = True
    seed = np.zeros_like(connected)
    seed[start] = True
    return ndimage.binary_propagation(seed, mask=connected)


def frontiers(grid, robot, weight=.05):
    edge = (grid.costs == FREE) & ndimage.binary_dilation(grid.costs == UNKNOWN, structure=ADJACENT)
    reachable = reachable_cells(grid, robot)
    if reachable is not None:
        edge &= reachable
    labels, _ = ndimage.label(edge, structure=ADJACENT)
    result = []
    for index, region in enumerate(ndimage.find_objects(labels), 1):
        cells = np.argwhere(labels[region] == index)
        if len(cells) < 5:
            continue
        xy = grid.xy(cells + [region[0].start, region[1].start])
        center = xy.mean(axis=0)
        point = xy[np.linalg.norm(xy - robot, axis=1).argmin()]
        score = len(xy) * weight - np.linalg.norm(center - robot)
        result.append(dict(center=center.tolist(), point=point.tolist(), size=len(xy), score=float(score)))
    return sorted(result, key=lambda item: item['score'], reverse=True)


def line_cells(start, end):
    a, b = np.asarray(start), np.asarray(end)
    count = int(np.abs(b - a).max()) + 1
    return np.unique(np.rint(np.linspace(a, b, count)).astype(int), axis=0)


def aabb_surface_distance(point, aabb):
    lo, hi = np.asarray(aabb)[:, :2]
    return math.dist(point, np.clip(point, lo, hi))


def aabb_line_blocked(grid, point, aabb):
    lo, hi = np.asarray(aabb)[:, :2]
    nearest = np.clip(point, lo, hi)
    dest = grid.cell(nearest)
    return any(grid.cost(tuple(cell)) == LETHAL and
               not ((grid.xy(cell) >= lo) & (grid.xy(cell) <= hi)).all()
               for cell in line_cells(grid.cell(point), dest))


def footprint_clear(grid, polygon):
    """Require known nonlethal cells intersecting the current convex footprint."""
    low = np.asarray(grid.cell(polygon.min(axis=0)))
    high = np.asarray(grid.cell(polygon.max(axis=0)))
    if np.any(low < 0) or np.any(high >= grid.costs.shape):
        return False
    y, x = np.mgrid[low[0]:high[0] + 1, low[1]:high[1] + 1]
    centers = grid.xy(np.stack((y, x), axis=-1))
    edges = np.roll(polygon, -1, axis=0) - polygon
    orientation = math.copysign(1., np.cross(polygon, edges).sum())
    offsets = centers[..., None, :] - polygon
    padding = np.abs(edges).sum(axis=1) * grid.resolution / 2.
    overlaps = (orientation * np.cross(edges, offsets) >= -padding).all(axis=-1)
    return not np.any((grid.costs[y, x] >= LETHAL) & overlaps)


def radial_points(grid, robot, instance, radii, *, from_aabb=False, diagnostics=None):
    center = np.asarray(instance['centroid'][:2])
    lo, hi = np.asarray(instance['aabb'])[:, :2]
    result = []
    cost_rejected = sight_rejected = 0
    for radius in radii:
        for angle in np.deg2rad(np.arange(0, 360, 15)):
            direction = np.array([math.cos(angle), math.sin(angle)])
            distance = radius
            if from_aabb:
                # Intersect the ray with the first side of the expanded XY rectangle.
                boundary = np.where(direction >= 0, hi + radius, lo - radius)
                axes = direction != 0
                distance = min((boundary[axes] - center[axes]) / direction[axes])
            point = center + distance * direction
            start = grid.cell(point)
            if grid.cost(start) >= INSCRIBED:
                cost_rejected += 1
                continue
            if aabb_line_blocked(grid, point, instance['aabb']):
                sight_rejected += 1
                continue
            result.append(point.tolist())
    if diagnostics is not None:
        diagnostics.update(sampled=24 * len(radii), rejected_cost=cost_rejected,
                           rejected_line_of_sight=sight_rejected)
    return sorted(result, key=lambda point: math.dist(point, robot))


def approach_points(grid, robot, instance, *, previous=None, other_side=False):
    reachable = reachable_cells(grid, robot)
    if reachable is None:
        return []
    choices = radial_points(grid, robot, instance, (.5, .7, .9), from_aabb=True)
    choices = [point for point in choices if reachable[grid.cell(point)]]
    if previous is not None:
        choices = [point for point in choices if grid.cell(point) != grid.cell(previous)]
    if other_side:
        cx, cy = instance['centroid'][:2]
        old_angle = math.atan2(previous[1] - cy, previous[0] - cx)
        alternate = [point for point in choices if abs(math.remainder(
            math.atan2(point[1] - cy, point[0] - cx) - old_angle, math.tau)) >= math.pi / 4]
        choices = alternate or choices
    close = [point for point in choices
             if aabb_surface_distance(point, instance['aabb']) <= APPROACH_SURFACE_LIMIT]
    low_cost = [point for point in close if grid.cost(grid.cell(point)) < 128]
    return low_cost or close or choices


def verification_points(grid, robot, instance, policy, previous, camera=None, *,
                        diagnostics=None, corners=None):
    """Return known, visible costmap cells in increasing distance from the robot."""
    radii = (1., 1.25, 1.5) if policy == 'near' else (2.5, 3., 3.5, 4.)
    radial = radial_points(grid, robot, instance, radii, diagnostics=diagnostics)
    candidates = [point for point in radial
                  if previous is None or math.dist(point, previous) >= 1.]
    if diagnostics is not None:
        diagnostics.update(rejected_spacing=len(radial) - len(candidates),
                           rejected_full_view=0, full_view_fallback=False)
    if policy == 'near' or camera is None:
        return [(point, None if policy == 'near' else False) for point in candidates]

    height, (camera_offset, base_from_camera), intrinsics = camera
    center = instance['centroid']
    if corners is None:
        corners = aabb_corners(instance['aabb'])
    width, height_px = IMAGE_SIZE
    full = []
    for point in candidates:
        yaw = math.atan2(center[1] - point[1], center[0] - point[0])
        rotation = Rotation.from_euler('z', yaw)
        position = np.array([*point, height]) + rotation.apply(camera_offset)
        pixels = camera_pixels(corners, position, rotation * base_from_camera, intrinsics)
        if len(pixels) == 8 and ((pixels >= 10) & (pixels <= [width - 10, height_px - 10])).all():
            full.append((point, True))
    if diagnostics is not None:
        diagnostics.update(rejected_full_view=len(candidates) - len(full),
                           full_view_fallback=bool(candidates and not full))
    return full or [(point, False) for point in candidates]
