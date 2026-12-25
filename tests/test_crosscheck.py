"""Delay-and-Doppler cross-check: which nodes in a solver input see one aircraft.

Synthetic geometry throughout, on a made-up site: receivers and transmitters
are laid out in a local east/north frame and converted to lat/lon, and every
measurement is computed from a chosen truth here — the delay from the bistatic
range, the Doppler from a finite difference of that range along the aircraft's
velocity — rather than through the module's own model.  So these pin the
physics, and a sign or unit slip in the module would fail them.
"""

import copy
import json
import math
import pickle

import numpy as np
import pytest

from retina_geolocator.constants import C_KM_S, C_KM_US
from retina_geolocator.crosscheck import _ALT_LADDER_KM, _curve_crossings, select_crosscheck
from retina_geolocator.multinode_solver import _enu_km_to_lla, _lla_to_enu_km

REF = (40.0, -100.0)  # nowhere in particular

# (rx east, north, up km), (tx east, north, up km), carrier Hz — a ring of
# receivers around the origin, each listening to a transmitter of its own.
_LAYOUT = {
    "n1": ((-32.0, 10.0, 0.30), (18.0, 52.0, 0.50), 98.1e6),
    "n2": ((28.0, 22.0, 0.25), (-40.0, 30.0, 0.45), 101.5e6),
    "n3": ((35.0, -18.0, 0.35), (-15.0, -55.0, 0.60), 94.7e6),
    "n4": ((-8.0, -36.0, 0.20), (44.0, 6.0, 0.40), 105.3e6),
    "n5": ((-38.0, -20.0, 0.30), (10.0, 40.0, 0.55), 92.9e6),
    "n6": ((6.0, 38.0, 0.25), (-48.0, -22.0, 0.50), 99.9e6),
    "n7": ((20.0, -40.0, 0.30), (-30.0, 48.0, 0.35), 103.7e6),
}


def _cfg(rx, tx, fc):
    rl = _enu_km_to_lla(*rx, *REF, 0.0)
    tl = _enu_km_to_lla(*tx, *REF, 0.0)
    return {
        "rx_lat": rl[0],
        "rx_lon": rl[1],
        "rx_alt_ft": rl[2] / 0.3048,
        "tx_lat": tl[0],
        "tx_lon": tl[1],
        "tx_alt_ft": tl[2] / 0.3048,
        "fc_hz": fc,
    }


CFGS = {nid: _cfg(*spec) for nid, spec in _LAYOUT.items()}

# Two aircraft: position (east, north, up km) and velocity (east, north, up m/s).
A_POS, A_VEL = (4.0, -3.0, 8.0), (180.0, 60.0, 0.0)
B_POS, B_VEL = (-14.0, 15.0, 4.5), (-90.0, -200.0, 0.0)


def _range_sum_km(nid, pos):
    rx, tx, _ = _LAYOUT[nid]
    return math.dist(pos, tx) + math.dist(pos, rx)


def _meas(nid, pos=A_POS, vel=A_VEL, d_delay_us=0.0, d_doppler_hz=0.0, snr=15.0):
    rx, tx, fc = _LAYOUT[nid]
    delay_us = (_range_sum_km(nid, pos) - math.dist(rx, tx)) / C_KM_US
    dt = 1e-3
    moved = tuple(p + v * 1e-3 * dt for p, v in zip(pos, vel))
    doppler_hz = -(fc / C_KM_S) * (_range_sum_km(nid, moved) - _range_sum_km(nid, pos)) / dt
    return {"node_id": nid, "delay_us": delay_us + d_delay_us, "doppler_hz": doppler_hz + d_doppler_hz, "snr": snr}


def _s_in(measurements, guess_offset_km=(3.0, -2.0)):
    lat, lon, _ = _enu_km_to_lla(A_POS[0] + guess_offset_km[0], A_POS[1] + guess_offset_km[1], 0.0, *REF, 0.0)
    return {
        "initial_guess": {"lat": lat, "lon": lon, "alt_km": 6.0},
        "initial_velocity": {"vel_east_ms": 0.0, "vel_north_ms": 0.0},
        "measurements": measurements,
        "n_nodes": len(measurements),
    }


def _offset_km(selection, pos=A_POS):
    east, north, _ = _lla_to_enu_km(selection["lat"], selection["lon"], 0.0, *REF, 0.0)
    return math.hypot(east - pos[0], north - pos[1])


def _is_plain(obj):
    """Only str / int / bool / finite float in dicts keyed by str and lists: no numpy, no NaN."""
    if type(obj) is dict:
        return all(type(k) is str and _is_plain(v) for k, v in obj.items())
    if type(obj) is list:
        return all(_is_plain(v) for v in obj)
    return type(obj) in (str, int, bool) or (type(obj) is float and math.isfinite(obj))


NAN, INF = float("nan"), float("inf")


class TestAgreement:
    def test_clean_scene_keeps_every_node_and_finds_the_aircraft(self):
        nodes = ["n1", "n2", "n3", "n4", "n5"]
        sel = select_crosscheck(_s_in([_meas(n) for n in nodes]), CFGS)

        assert sel["outcome"] == "agreed"
        assert sel["node_ids"] == nodes
        assert sel["input_node_ids"] == nodes
        assert sel["dropped_node_ids"] == [] and sel["adopted_node_ids"] == []
        assert _offset_km(sel) < 0.05
        assert sel["alt_km"] == pytest.approx(A_POS[2], abs=0.05)
        assert sel["speed_ms"] == pytest.approx(math.hypot(*A_VEL[:2]), abs=3.0)
        assert sel["max_delay_res_us"] < 0.05
        assert sel["max_doppler_res_hz"] < 1.0

    def test_far_guess_does_not_matter(self):
        """The pair curves are enumerated, not searched from the guess."""
        nodes = ["n1", "n2", "n3", "n4", "n5"]
        sel = select_crosscheck(_s_in([_meas(n) for n in nodes], guess_offset_km=(-25.0, 20.0)), CFGS)
        assert sel["outcome"] == "agreed" and sel["node_ids"] == nodes
        assert _offset_km(sel) < 0.05

    def test_node_on_another_aircraft_is_dropped(self):
        meas = [_meas(n) for n in ("n1", "n2", "n3", "n4", "n5")] + [_meas("n6", B_POS, B_VEL)]
        sel = select_crosscheck(_s_in(meas), CFGS)

        assert sel["outcome"] == "agreed"
        assert sel["node_ids"] == ["n1", "n2", "n3", "n4", "n5"]
        assert sel["dropped_node_ids"] == ["n6"]
        assert _offset_km(sel) < 0.05

    def test_doppler_alone_drops_a_node_whose_delay_fits(self):
        """The delay test cannot see this one: the foreign echo sits on the
        aircraft's own delay and differs only in how fast that delay moves."""
        meas = [_meas(n) for n in ("n1", "n2", "n3", "n4", "n5")] + [_meas("n6", d_doppler_hz=150.0)]
        sel = select_crosscheck(_s_in(meas), CFGS)

        assert sel["outcome"] == "agreed"
        assert sel["dropped_node_ids"] == ["n6"]
        delay_res, doppler_res = sel["node_residuals"]["n6"]
        assert abs(delay_res) < 0.1
        assert doppler_res == pytest.approx(150.0, abs=5.0)

    def test_residuals_are_reported_for_every_candidate(self):
        meas = [_meas(n) for n in ("n1", "n2", "n3", "n4", "n5")] + [_meas("n6", B_POS, B_VEL)]
        sel = select_crosscheck(_s_in(meas), CFGS)

        assert sorted(sel["node_residuals"]) == ["n1", "n2", "n3", "n4", "n5", "n6"]
        assert abs(sel["node_residuals"]["n6"][0]) > 3.0  # the dropped node's misfit is there to be read
        assert all(abs(sel["node_residuals"][n][0]) < 0.05 for n in sel["node_ids"])

    def test_three_nodes_one_foreign_do_not_agree(self):
        """Three delays always meet somewhere; it is the Doppler, and the
        altitude and speed that meeting point implies, that refuse this."""
        meas = [_meas("n1"), _meas("n2"), _meas("n3", B_POS, B_VEL)]
        sel = select_crosscheck(_s_in(meas), CFGS)

        assert sel["outcome"] == "no_agreement"
        assert sel["node_ids"] == []
        assert "lat" not in sel


class TestGates:
    def test_delay_gate_decides_a_marginal_node(self):
        meas = [_meas(n) for n in ("n1", "n2", "n3", "n4", "n5")] + [_meas("n6", d_delay_us=2.0)]

        loose = select_crosscheck(_s_in(meas), CFGS, delay_gate_us=3.0)
        tight = select_crosscheck(_s_in(meas), CFGS, delay_gate_us=1.0)

        assert "n6" in loose["node_ids"]
        assert tight["dropped_node_ids"] == ["n6"]
        assert tight["node_residuals"]["n6"][0] == pytest.approx(2.0, abs=0.2)
        assert (loose["delay_gate_us"], tight["delay_gate_us"]) == (3.0, 1.0)

    def test_doppler_gate_decides_a_marginal_node(self):
        meas = [_meas(n) for n in ("n1", "n2", "n3", "n4", "n5")] + [_meas("n6", d_doppler_hz=40.0)]

        loose = select_crosscheck(_s_in(meas), CFGS, doppler_gate_hz=60.0)
        tight = select_crosscheck(_s_in(meas), CFGS, doppler_gate_hz=20.0)

        assert "n6" in loose["node_ids"]
        assert tight["dropped_node_ids"] == ["n6"]


class TestPoolCandidates:
    def test_agreeing_pool_node_is_adopted_and_a_foreign_one_is_not(self):
        meas = [_meas("n1"), _meas("n2"), _meas("n3"), _meas("n4"), _meas("n5", B_POS, B_VEL)]
        sel = select_crosscheck(_s_in(meas), CFGS, pool_node_ids=["n4", "n5"])

        assert sel["outcome"] == "agreed"
        assert sel["input_node_ids"] == ["n1", "n2", "n3"]
        assert sel["pool_node_ids"] == ["n4", "n5"]
        assert sel["node_ids"] == ["n1", "n2", "n3", "n4"]
        assert sel["adopted_node_ids"] == ["n4"]
        assert sel["dropped_node_ids"] == []

    def test_two_node_input_with_one_agreeing_pool_node_is_uncorroborated(self):
        """A third delay can always be absorbed by altitude, so one extra node
        proves nothing about the pair."""
        meas = [_meas("n1"), _meas("n2"), _meas("n3")]
        sel = select_crosscheck(_s_in(meas), CFGS, pool_node_ids=["n3"])

        assert sel["outcome"] == "pair_uncorroborated"
        assert sel["node_ids"] == ["n1", "n2", "n3"]

    def test_two_node_input_with_two_agreeing_pool_nodes_is_corroborated(self):
        meas = [_meas("n1"), _meas("n2"), _meas("n3"), _meas("n4")]
        sel = select_crosscheck(_s_in(meas), CFGS, pool_node_ids=["n3", "n4"])

        assert sel["outcome"] == "agreed"
        assert sel["adopted_node_ids"] == ["n3", "n4"]

    def test_min_widen_is_the_callers_to_set(self):
        meas = [_meas("n1"), _meas("n2"), _meas("n3")]
        sel = select_crosscheck(_s_in(meas), CFGS, pool_node_ids=["n3"], min_widen=3)
        assert sel["outcome"] == "agreed"

    def test_pool_nodes_agreeing_among_themselves_are_not_a_verdict(self):
        """Both of the input's own nodes fail on Doppler and are dropped,
        leaving a set made of pool nodes alone — which says the pool saw an
        aircraft, not that this input did."""
        meas = [_meas("n1", d_doppler_hz=300.0), _meas("n2", d_doppler_hz=-300.0)]
        meas += [_meas(n) for n in ("n3", "n4", "n5")]
        sel = select_crosscheck(_s_in(meas), CFGS, pool_node_ids=["n3", "n4", "n5"])

        assert sel["outcome"] == "no_agreement"
        assert sel["node_ids"] == []


class TestAbstains:
    def test_no_initial_guess(self):
        s_in = _s_in([_meas(n) for n in ("n1", "n2", "n3")])
        del s_in["initial_guess"]
        assert select_crosscheck(s_in, CFGS) is None

    def test_fewer_than_three_usable_measurements(self):
        assert select_crosscheck(_s_in([_meas("n1"), _meas("n2")]), CFGS) is None
        # A node with no config, or a measurement with no Doppler, is not usable.
        unknown = dict(_meas("n3"), node_id="nx")
        assert select_crosscheck(_s_in([_meas("n1"), _meas("n2"), unknown]), CFGS) is None
        no_doppler = dict(_meas("n3"), doppler_hz=None)
        assert select_crosscheck(_s_in([_meas("n1"), _meas("n2"), no_doppler]), CFGS) is None

    def test_node_listed_twice(self):
        meas = [_meas("n1"), _meas("n2"), _meas("n3"), _meas("n3", B_POS, B_VEL)]
        assert select_crosscheck(_s_in(meas), CFGS) is None

    def test_initial_guess_without_a_finite_position(self):
        """A guess that is null, empty or not finite is no guess: abstain, do not raise."""
        for guess in (
            None,
            {},
            {"lat": 40.0},
            {"lat": None, "lon": -100.0},
            {"lat": NAN, "lon": -100.0},
            {"lat": 40.0, "lon": INF},
        ):
            s_in = dict(_s_in([_meas(n) for n in ("n1", "n2", "n3", "n4")]), initial_guess=guess)
            assert select_crosscheck(s_in, CFGS) is None, guess

    def test_arithmetic_breakdown_abstains(self):
        """A finite but absurd weight leaves the velocity solve singular (1e9) or
        overflows it to NaN (1e300).  Neither may raise or report NaN."""
        for weight in (1e9, 1e300):
            meas = [_meas(n) for n in ("n1", "n2", "n4", "n5")] + [dict(_meas("n3"), weight=weight)]
            assert select_crosscheck(_s_in(meas), CFGS) is None, weight


class TestUnusableValues:
    """Nulls, NaNs and infinities in the input are left out or defaulted, never
    computed with: a NaN passes every ``>`` gate, so one that got in would be
    kept as agreeing and reported as a NaN residual."""

    NODES = ("n1", "n2", "n3", "n4", "n5")

    def _clean(self, **kwargs):
        return select_crosscheck(_s_in([_meas(n) for n in self.NODES]), CFGS, **kwargs)

    def test_non_finite_delay_or_doppler_is_not_usable(self):
        clean = self._clean()
        for field in ("delay_us", "doppler_hz"):
            for value in (NAN, INF, -INF):
                extra = dict(_meas("n6"), **{field: value})
                meas = [_meas(n) for n in self.NODES] + [extra]
                # As an input node and as a pool node it is simply not there.
                assert select_crosscheck(_s_in(meas), CFGS) == clean, (field, value)
                assert select_crosscheck(_s_in(meas), CFGS, pool_node_ids=["n6"]) == clean, (field, value)
                # And it does not count toward the three the stage needs.
                assert select_crosscheck(_s_in([_meas("n1"), _meas("n2"), extra]), CFGS) is None

    def test_missing_snr_and_non_finite_weight_fall_back(self):
        no_snr = [dict(_meas(n), snr=0) for n in self.NODES]
        expected = select_crosscheck(_s_in(no_snr), CFGS)
        for snr in (None, NAN):
            meas = [dict(_meas(n), snr=snr) for n in self.NODES]
            assert select_crosscheck(_s_in(meas), CFGS) == expected, snr
        # A pool measurement arrives with whatever SNR its track had, None included.
        pooled = [_meas("n1"), _meas("n2"), _meas("n3"), dict(_meas("n4"), snr=None)]
        assert select_crosscheck(_s_in(pooled), CFGS, pool_node_ids=["n4"])["adopted_node_ids"] == ["n4"]

        clean = self._clean()
        for weight in (None, NAN, INF):
            meas = [dict(_meas(n), weight=weight) for n in self.NODES]
            assert select_crosscheck(_s_in(meas), CFGS) == clean, weight

    def test_velocity_seed_that_is_not_finite_is_no_seed(self):
        clean = self._clean()
        for seed in (None, {}, {"vel_east_ms": NAN, "vel_north_ms": 0.0}, {"vel_east_ms": 0.0, "vel_north_ms": INF}):
            s_in = dict(_s_in([_meas(n) for n in self.NODES]), initial_velocity=seed)
            assert select_crosscheck(s_in, CFGS) == clean, seed

    def test_node_config_nulls_default_and_non_finite_values_disqualify(self):
        s_in = _s_in([_meas(n) for n in self.NODES])
        clean = self._clean()

        # The carrier under its other name, with or without a null fc_hz beside it.
        legacy = {k: v for k, v in CFGS["n3"].items() if k != "fc_hz"}
        legacy["FC"] = CFGS["n3"]["fc_hz"]
        assert select_crosscheck(s_in, dict(CFGS, n3=legacy)) == clean
        assert select_crosscheck(s_in, dict(CFGS, n3=dict(legacy, fc_hz=None))) == clean

        # A null altitude reads as an absent one (0 ft), as the LM reads it.
        absent = {k: v for k, v in CFGS["n3"].items() if k != "rx_alt_ft"}
        null = dict(CFGS["n3"], rx_alt_ft=None)
        assert select_crosscheck(s_in, dict(CFGS, n3=null)) == select_crosscheck(s_in, dict(CFGS, n3=absent))

        # A coordinate or carrier that is not a finite number cannot place the node.
        for key in ("rx_lat", "tx_lon", "tx_alt_ft", "fc_hz"):
            sel = select_crosscheck(s_in, dict(CFGS, n3=dict(CFGS["n3"], **{key: NAN})))
            assert sel["input_node_ids"] == ["n1", "n2", "n4", "n5"], key
            assert "n3" not in sel["node_residuals"] and _is_plain(sel), key


class TestContract:
    def test_picklable_for_spawn_pool(self):
        assert pickle.loads(pickle.dumps(select_crosscheck)) is select_crosscheck
        sel = select_crosscheck(_s_in([_meas(n) for n in ("n1", "n2", "n3", "n4")]), CFGS)
        assert pickle.loads(pickle.dumps(sel)) == sel

    def test_selection_is_plain_json_for_every_outcome(self):
        """The dict crosses a process pool, sits on a history record and is
        served as JSON: no numpy scalars, no NaN, whatever the outcome."""
        agreed = select_crosscheck(
            _s_in([_meas(n) for n in ("n1", "n2", "n3", "n4")] + [_meas("n6", B_POS, B_VEL)]), CFGS
        )
        pair = select_crosscheck(_s_in([_meas("n1"), _meas("n2"), _meas("n3")]), CFGS, pool_node_ids=["n3"])
        refused = select_crosscheck(_s_in([_meas("n1"), _meas("n2"), _meas("n3", B_POS, B_VEL)]), CFGS)

        assert [s["outcome"] for s in (agreed, pair, refused)] == ["agreed", "pair_uncorroborated", "no_agreement"]
        for sel in (agreed, pair, refused):
            assert _is_plain(sel), sel
            assert json.loads(json.dumps(sel, allow_nan=False)) == sel

    def test_input_is_not_mutated(self):
        s_in = _s_in([_meas(n) for n in ("n1", "n2", "n3", "n4")] + [_meas("n6", B_POS, B_VEL)])
        before = copy.deepcopy(s_in)
        select_crosscheck(s_in, CFGS, pool_node_ids=["n6"])
        assert s_in == before

    def test_measurement_weight_is_honoured(self):
        """An explicit weight wins over the SNR-derived one, as it does in the LM."""
        meas = [dict(_meas(n), weight=0.5) for n in ("n1", "n2", "n3", "n4")]
        sel = select_crosscheck(_s_in(meas), CFGS)
        assert sel["outcome"] == "agreed" and len(sel["node_ids"]) == 4


class TestCurveCrossings:
    def _pair(self, a, b, pos):
        tx = np.array([_LAYOUT[a][1], _LAYOUT[b][1]], float)
        rx = np.array([_LAYOUT[a][0], _LAYOUT[b][0]], float)
        baseline = np.linalg.norm(tx - rx, axis=1)
        range_sum = np.array([_range_sum_km(a, pos), _range_sum_km(b, pos)])
        return tx, rx, baseline, range_sum

    def test_every_crossing_lies_on_both_ellipsoids(self):
        tx, rx, baseline, range_sum = self._pair("n1", "n3", A_POS)
        xy, valid = _curve_crossings(tx, rx, baseline, range_sum, _ALT_LADDER_KM)

        assert valid.any()
        for h, r in zip(*np.nonzero(valid)):
            p = np.array([xy[h, r, 0], xy[h, r, 1], _ALT_LADDER_KM[h]])
            got = np.linalg.norm(tx - p, axis=1) + np.linalg.norm(rx - p, axis=1)
            assert got == pytest.approx(range_sum, abs=1e-6)

    def test_the_aircraft_is_one_of_the_crossings_at_its_altitude(self):
        tx, rx, baseline, range_sum = self._pair("n2", "n4", A_POS)
        xy, valid = _curve_crossings(tx, rx, baseline, range_sum, np.array([A_POS[2]]))

        hits = [math.dist(xy[0, r], A_POS[:2]) for r in np.nonzero(valid[0])[0]]
        assert hits and min(hits) < 1e-6

    def test_a_delay_no_target_could_produce_yields_nothing(self):
        tx, rx, baseline, _ = self._pair("n1", "n3", A_POS)
        xy, valid = _curve_crossings(tx, rx, baseline, baseline * 0.9, _ALT_LADDER_KM)  # range sum below the baseline
        assert not valid.any()
