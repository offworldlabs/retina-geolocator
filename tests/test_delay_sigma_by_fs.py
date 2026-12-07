"""Delay sigma follows the node's range-bin width.

_SIGMA_DELAY_US is the sub-bin delay accuracy at the 2 MHz reference sample
rate.  A node sampling slower has proportionally wider range bins, so its delay
must carry proportionally less weight, or one coarse node (an FM illuminator at
500 kHz) drags a fix built from finer nodes.
"""

import numpy as np

from retina_geolocator.multinode_solver import (
    _SIGMA_DELAY_US,
    MultiNodeMeasurement,
    NodeSetup,
    _delay_scale,
    _jacobian_function_free,
    _residual_function_free,
)


def test_scale_is_reference_over_sample_rate_and_never_below_one():
    assert _delay_scale(2_000_000) == 1.0
    assert _delay_scale(500_000) == 4.0
    assert _delay_scale(8_000_000) == 1.0  # finer than reference: keep the reference sigma
    assert _delay_scale(None) == 1.0  # configs without a sample rate are unchanged
    assert _delay_scale(0) == 1.0


def test_node_setup_carries_the_scaled_inverse_sigma():
    fine = NodeSetup("a", (0, 0, 0), (10, 0, 0), 201e6, 2_000_000)
    coarse = NodeSetup("b", (0, 0, 0), (10, 0, 0), 101.1e6, 500_000)
    legacy = NodeSetup("c", (0, 0, 0), (10, 0, 0), 201e6)
    assert fine.inv_sigma_delay == legacy.inv_sigma_delay == 1.0 / _SIGMA_DELAY_US
    assert coarse.inv_sigma_delay == fine.inv_sigma_delay / 4.0


def test_coarse_delay_residual_is_down_weighted_and_jacobian_tracks_it():
    setups = {
        "a": NodeSetup("a", (0.0, 0.0, 0.0), (-20.0, 25.0, 0.0), 183e6, 2_000_000),
        "fm": NodeSetup("fm", (0.0, 0.0, 0.0), (30.0, -18.0, 0.0), 101.1e6, 500_000),
    }
    meas = [
        MultiNodeMeasurement("a", 42.0, -201.0, 14.0),
        MultiNodeMeasurement("fm", 55.0, -120.0, 14.0),
    ]
    state = np.array([12.0, 18.0, 9.0, 180.0, 120.0, 3.0])
    r = _residual_function_free(state, setups, meas)
    setups_flat = dict(setups, fm=NodeSetup("fm", (0.0, 0.0, 0.0), (30.0, -18.0, 0.0), 101.1e6, 2_000_000))
    r_flat = _residual_function_free(state, setups_flat, meas)
    assert np.isclose(r[2], r_flat[2] / 4.0)  # fm delay residual
    assert np.isclose(r[0], r_flat[0]) and np.isclose(r[3], r_flat[3])  # others unchanged

    J = _jacobian_function_free(state, setups, meas)
    num = np.zeros_like(J)
    for k in range(len(state)):
        h = 1e-6 * max(abs(state[k]), 1.0)
        sp, sm = state.copy(), state.copy()
        sp[k] += h
        sm[k] -= h
        num[:, k] = (
            _residual_function_free(sp, setups, meas) - _residual_function_free(sm, setups, meas)
        ) / (2 * h)
    assert (np.abs(J - num) / np.maximum(np.abs(num), 1e-6)).max() < 1e-4
