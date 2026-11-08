"""Check the diagnostic inference, not a new fusion implementation."""

import numpy as np

from semantic_mapping.offline.trace_quality_evidence import best_truth_margin


def test_no_correct_top1_observation_does_not_prove_input_insufficiency():
    # Both frames are wrong, but their different false classes cancel out.
    p = np.array([[.45, .55, 0.], [.45, 0., .55]])
    assert np.all(p.argmax(1) != 0)
    assert np.isclose(best_truth_margin(p, 0), .175)


def test_consistently_dominated_truth_cannot_be_rescued_by_positive_weights():
    p = np.array([[.2, .8], [.3, .7]])
    assert np.isclose(best_truth_margin(p, 0), -.4)
