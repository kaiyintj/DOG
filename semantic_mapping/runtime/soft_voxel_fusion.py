"""Experimental spatial association of already admitted source/voxel evidence.

Only the offline perturbation experiment uses this function. Source attribution
and time admission remain the caller's responsibility; the online map is unchanged.
"""

from itertools import product

import numpy as np


def soft_voxel_updates(positions, budgets, probabilities, voxel_size, frame_budget):
    """Split each measured centroid's evidence between its eight grid centers.

    Trilinear coefficients sum to one per input. Merge contributions from the
    same source before applying its existing per-target frame budget. Thus the
    spatial split cannot manufacture evidence or count eight independent views.
    The class distribution is never compared with the existing map label.
    """
    grid = np.asarray(positions, dtype=float) / voxel_size - .5
    lower = np.floor(grid).astype(np.int64)
    fraction = grid - lower
    offsets = np.array(list(product((0, 1), repeat=3)))
    keys = lower[:, None, :] + offsets[None, :, :]
    weights = np.prod(np.where(offsets[None, :, :] == 1,
                               fraction[:, None, :], 1. - fraction[:, None, :]), axis=2)
    mass = np.asarray(budgets)[:, None] * weights
    positive = mass > 0
    unique, inverse = np.unique(keys[positive], axis=0, return_inverse=True)
    amounts = np.bincount(inverse, weights=mass[positive], minlength=len(unique))
    evidence = np.zeros((len(unique), probabilities.shape[1]))
    for c in range(probabilities.shape[1]):
        evidence[:, c] = np.bincount(
            inverse, weights=(mass * probabilities[:, c, None])[positive], minlength=len(unique))
    return unique, np.minimum(amounts, frame_budget), evidence / amounts[:, None]
