"""Delay-and-Doppler cross-check: which nodes in a solver input see ONE aircraft?

``select_crosscheck(s_in, node_cfgs, pool_node_ids=(), ...) -> dict | None`` is
a hypothesis stage ahead of the LM solve, like ``consensus.select_consensus``.
It answers one question — which of the candidate measurements agree with each
other on both delay and Doppler — and returns a *selection* dict, never a
position fix for publication:

    {
        "outcome": str,               # see below
        "node_ids": [...],            # the largest agreeing set, sorted ([] if none)
        "input_node_ids": [...],      # the input's own usable nodes, sorted
        "pool_node_ids": [...],       # pool candidates that took part, sorted
        "dropped_node_ids": [...],    # input nodes outside the agreeing set
        "adopted_node_ids": [...],    # pool nodes inside it
        "lat": float, "lon": float,   # agreeing-set position, for observability
        "alt_km": float,              # its height above the tangent plane at the
                                      # association guess (solved, not pinned)
        "speed_ms": float,            # horizontal speed of its velocity fit
        "node_residuals": {nid: [delay_us, doppler_hz]},  # EVERY candidate, signed
        "max_delay_res_us": float,    # over the agreeing set
        "max_doppler_res_hz": float,  # over the agreeing set
        "n_pairs": int,               # generator pairs tried
        "n_candidates": int,          # hypotheses supported by >= 3 nodes
        "delay_gate_us": float, "doppler_gate_hz": float,  # gates in force
    }

``lat`` through ``max_doppler_res_hz`` describe the agreeing set, so they are
present only when there is one ("agreed" and "pair_uncorroborated").  A
"no_agreement" selection has none of them, residuals included, and its
``node_ids``, ``dropped_node_ids`` and ``adopted_node_ids`` are all empty.
Residuals are measured minus predicted.  Every value is a plain Python type
and every number the stage computes is finite, so the dict pickles and
serialises as strict JSON (the two gates are echoed as they were given).

``outcome`` is one of:

    "agreed"               a set of >= 3 nodes agrees; ``node_ids`` is what a
                           caller acting on the stage would solve on.
    "pair_uncorroborated"  a two-node input found fewer than ``min_widen``
                           agreeing nodes in all.  ``node_ids`` still reports
                           the set, but one extra node is no corroboration
                           (see "Why two tests" below).
    "no_agreement"         no three candidates agree on one aircraft.
                           ``node_ids`` is empty and there is no position.
                           Also the answer when fewer than two of the usable
                           measurements are the input's own: pool nodes
                           generate no hypotheses, so there is nothing to test.

Returns None (abstain) when the stage cannot run at all: no initial_guess with
a finite lat and lon, fewer than three usable measurements, a node appearing
twice among them, or arithmetic that breaks down (finite inputs of absurd
magnitude).  No number in ``s_in`` or ``node_cfgs`` makes it raise, whether
missing, null, NaN, infinite or absurdly large.

A measurement is usable when its node has a config and it carries a finite
delay and Doppler.  Node configs are read as the LM reads them (a missing or
null coordinate or altitude is 0, the carrier is ``fc_hz``, else ``FC``, else
195 MHz), except that a value which is not a finite number makes the node
unusable.  A weight that is missing or not finite falls back to the SNR
weight, an SNR that is missing or not finite to a weight of 1, and a velocity
seed that is not finite to no seed.

Method.  Every pair of the input's own nodes (the 15 best-conditioned pairs
when there are more) generates exact position hypotheses: at each step of an
altitude ladder the two delay ellipsoids are sliced into two conics, and their
crossings (at most four) come from one quartic, solved for the whole ladder at
once.  No seed, no iteration, no sampling — the pair's whole solution curve is
enumerated.  A hypothesis is *supported* by another node when that node's
delay fits there.  The largest support sets are then refined (an exact
position on the set, altitude free) and tested twice: every node's delay must
fit that position, and one near-level velocity must explain every node's
Doppler at it.  The worst offender is dropped and the set re-tested until it
passes or falls below three nodes.  The largest surviving set wins.
Hypotheses are refined in order of support, at most ten of them, and
refinement stops once none left has more support than the set in hand: of two
surviving sets of equal size the better fit wins, but a hypothesis whose
support is no larger than the set in hand is never refined to compete with it.

Why two tests.  Three delays always meet at some point when altitude is free,
so a three-node set cannot be tested on delay at all — its only spare
equation is Doppler, and a free velocity absorbs much of that too.  Delay
redundancy starts at four nodes.  That is why a two-node input needs
``min_widen`` agreeing nodes (default 4) before the set counts: a single extra
node can always be absorbed by altitude, and treating it as corroboration is
what turns a cross-aircraft pairing into a confident three-node solve.

Pool candidates.  ``pool_node_ids`` names measurements in ``s_in`` that came
from the association round's shared-track pool rather than from the clustered
input.  They vote and can be adopted, but never generate hypotheses and a set
made only of pool nodes is not a verdict about this input.

The caller is expected to have dead-reckoned every measurement onto one epoch
first (backend/services/tasks/solver.py's align_measurement_epochs); this
module treats the set as simultaneous.  Module-level and side-effect-free, so
it is picklable for the solver's spawn process pool.

Gates.  ``delay_gate_us`` and ``doppler_gate_hz`` default to the tolerances
the solver's own residual gates already use (3 us rms_delay, 60 Hz at n=3).
Against the simulator's noise (0.1-0.2 us, 2-4 Hz) tighter gates do better —
1 us / 20 Hz on association_bench.py — but real residuals are wider than the
simulator's, so the right values for a live fleet have to be read off live
data.  ``node_residuals`` is there for exactly that.
"""

from __future__ import annotations

import math

import numpy as np

from .constants import C_KM_S, C_KM_US
from .multinode_solver import _enu_km_to_lla, _lla_to_enu_km, snr_weight

# Altitude ladder the pair curves are enumerated on, km.  0.3 km steps: a
# crossing slides ~0.35 km per km of altitude (median), so a third node's
# delay moves well under the scan gate between rungs.
_ALT_LADDER_KM = np.arange(0.3, 13.81, 0.3)
# Search box around the association guess, km (east and north).
_BOX_KM = 90.0
# Delay fit on the ladder, before refinement.  Never tighter than the gate
# itself: the ladder quantises altitude, the refinement does not.
_SCAN_GATE_FLOOR_US = 3.0
# A refined set must sit at a plausible altitude; one that only closes above
# this is three delays meeting where no aircraft flies.
_ALT_MAX_KM = 14.5
# Horizontal speed ceiling for the agreeing velocity.  The LM bounds each
# component at 300 m/s; a fit pressed against that box is not a fit.
_V_MAX_MS = 290.0
_MAX_PAIRS = 15
_MAX_REFINE = 10
_MIN_SEP_KM = 2.0

# Noise model, same sigmas the LM weights its residuals with.
_SIG_D_KM = 0.1 * C_KM_US
_SIG_F_HZ = 2.0
# Soft level-flight prior on the velocity fit (the LM uses a hard +-20 m/s
# bound on vz) and a weak pull toward the association's velocity seed.
_SIG_VZ_MS = 8.0
_SIG_VH_MS = 150.0
_V_BOUND_MS, _VZ_BOUND_MS = 300.0, 20.0
_Z_MIN_KM, _Z_MAX_KM = 0.05, 20.0


def _finite(value, default=None):
    """``value`` as a finite float; ``default`` when it is None, not a number, or not finite."""
    try:
        number = float(value)
    except (TypeError, ValueError):
        return default
    return number if math.isfinite(number) else default


def _cfg_number(cfg: dict, key: str, default=0.0):
    """A node-config number: ``default`` when absent or None (the LM's reading), NaN when not a number."""
    value = cfg.get(key)
    return default if value is None else _finite(value, math.nan)


def _geometry(ref, s_in: dict, node_cfgs: dict):
    """ENU geometry (km, about ``ref``, the association guess) for every usable measurement.

    Usable: the node has a config whose coordinates and carrier are finite, and
    the measurement carries a finite delay and Doppler.  Anything else is left
    out, exactly as a measurement with no config or no Doppler is.
    """
    tx, rx, k, tau, fd, w, nids = [], [], [], [], [], [], []
    for m in s_in.get("measurements") or []:
        cfg = node_cfgs.get(m.get("node_id"))
        delay_us, doppler_hz = _finite(m.get("delay_us")), _finite(m.get("doppler_hz"))
        if cfg is None or delay_us is None or doppler_hz is None:
            continue
        site = [_cfg_number(cfg, key) for key in ("rx_lat", "rx_lon", "rx_alt_ft", "tx_lat", "tx_lon", "tx_alt_ft")]
        fc_hz = _cfg_number(cfg, "fc_hz", None)
        if fc_hz is None:
            fc_hz = _cfg_number(cfg, "FC", 195e6)
        if not all(math.isfinite(x) for x in (*site, fc_hz)):
            continue
        rx.append(_lla_to_enu_km(site[0], site[1], site[2] * 0.3048, *ref))
        tx.append(_lla_to_enu_km(site[3], site[4], site[5] * 0.3048, *ref))
        k.append(fc_hz / C_KM_S)
        tau.append(delay_us)
        fd.append(doppler_hz)
        # A weight or SNR that is missing or not finite says nothing: fall back
        # (weight -> the SNR weight, SNR -> the no-SNR weight of 1).
        weight = _finite(m.get("weight"))
        w.append(weight if weight is not None else snr_weight(_finite(m.get("snr"), 0.0)))
        nids.append(m["node_id"])
    tx_a, rx_a = np.array(tx, float).reshape(-1, 3), np.array(rx, float).reshape(-1, 3)
    baseline = np.linalg.norm(tx_a - rx_a, axis=1)
    range_sum = np.array(tau, float) * C_KM_US + baseline
    return tx_a, rx_a, np.array(k, float), baseline, range_sum, np.array(fd, float), np.array(w, float), nids


def _unit_sum(p, tx, rx):
    """Sum of the unit vectors target->TX and target->RX per node, and the range sum."""
    dtx, drx = tx - p, rx - p
    ntx, nrx = np.linalg.norm(dtx, axis=1), np.linalg.norm(drx, axis=1)
    return dtx / ntx[:, None] + drx / nrx[:, None], ntx + nrx


def _curve_crossings(tx, rx, baseline, range_sum, hs):
    """Every crossing of two delay ellipsoids, at each altitude in ``hs``.

    tx/rx are (2, 3), baseline/range_sum (2,).  Returns xy (H, 4, 2) and valid
    (H, 4).  Each ellipsoid sliced at altitude h is a conic in (x, y); writing
    the first as a circle in its own principal frame, x = c + sqrt(k) M e(t),
    turns the second into a trigonometric polynomial of degree two in t, i.e.
    a quartic in z = exp(it) whose unit-modulus roots are the crossings.  The
    quartic is solved for all altitudes at once through its companion matrix.
    """
    n_h = len(hs)
    xy = np.zeros((n_h, 4, 2))
    valid = np.zeros((n_h, 4), bool)
    quads = []
    for i in (0, 1):
        a = 0.5 * range_sum[i]
        b2 = a * a - 0.25 * baseline[i] * baseline[i]
        if b2 <= 1e-9 or baseline[i] < 1e-9:
            return xy, valid
        mid = 0.5 * (tx[i] + rx[i])
        u = (rx[i] - tx[i]) / baseline[i]
        q = np.eye(3) / b2 + (1.0 / (a * a) - 1.0 / b2) * np.outer(u, u)
        q0 = np.stack([np.full(n_h, -mid[0]), np.full(n_h, -mid[1]), hs - mid[2]], axis=1)
        qq = q0 @ q
        quads.append((q[:2, :2], qq[:, :2], np.einsum("hi,hi->h", q0, qq) - 1.0))
    (a1, b1, k1), (a2, b2v, k2) = quads
    lam, vecs = np.linalg.eigh(a1)
    if lam[0] <= 0:
        return xy, valid
    ctr = -(b1 @ np.linalg.inv(a1))
    kk = -(k1 + np.einsum("hi,hi->h", b1, ctr))
    ok = kk > 1e-12
    kks = np.where(ok, kk, 1.0)
    sk = np.sqrt(kks)
    m0 = vecs / np.sqrt(lam)
    s0 = m0.T @ a2 @ m0
    wv = sk[:, None] * ((ctr @ a2 + b2v) @ m0)
    k0 = np.einsum("hi,ij,hj->h", ctr, a2, ctr) + 2.0 * np.einsum("hi,hi->h", b2v, ctr) + k2
    c0 = k0 + 0.5 * kks * (s0[0, 0] + s0[1, 1])
    c1, d1 = 2.0 * wv[:, 0], 2.0 * wv[:, 1]
    c2, d2 = 0.5 * kks * (s0[0, 0] - s0[1, 1]), kks * s0[0, 1]
    lead = 0.5 * (c2 - 1j * d2)
    scale = np.maximum.reduce([np.abs(lead), 0.5 * np.hypot(c1, d1), np.abs(c0)])
    ok &= np.abs(lead) > 1e-13 * np.maximum(1.0, scale)
    leads = np.where(ok, lead, 1.0)
    comp = np.zeros((n_h, 4, 4), complex)
    comp[:, 1, 0] = comp[:, 2, 1] = comp[:, 3, 2] = 1.0
    comp[:, 0, 3] = -0.5 * (c2 + 1j * d2) / leads
    comp[:, 1, 3] = -0.5 * (c1 + 1j * d1) / leads
    comp[:, 2, 3] = -c0 / leads
    comp[:, 3, 3] = -0.5 * (c1 - 1j * d1) / leads
    z = np.linalg.eigvals(comp)
    valid = ok[:, None] & (np.abs(np.abs(z) - 1.0) < 2e-3)
    t = np.angle(z)
    e0, e1, f1, e2, f2 = (v[:, None] for v in (c0, c1, d1, c2, d2))

    def _g(tt):
        return e0 + e1 * np.cos(tt) + f1 * np.sin(tt) + e2 * np.cos(2 * tt) + f2 * np.sin(2 * tt)

    with np.errstate(all="ignore"):
        # Newton on the real trigonometric form: the eigenvalues are roots of
        # the complex quartic to ~1e-8, and three steps take them to rounding.
        for _ in range(3):
            dg = -e1 * np.sin(t) + f1 * np.cos(t) - 2 * e2 * np.sin(2 * t) + 2 * f2 * np.cos(2 * t)
            t = np.where(valid, t - _g(t) / np.where(np.abs(dg) < 1e-12, 1e-12, dg), t)
        valid &= np.abs(_g(t)) < 1e-6 * np.maximum(1.0, scale)[:, None]
    # A tangency is a double root: keep one of the pair.
    tm = np.where(valid, np.mod(t, 2 * np.pi), np.inf)
    order = np.argsort(tm, axis=1)
    ts = np.take_along_axis(tm, order, axis=1)
    dup_sorted = np.zeros_like(valid)
    with np.errstate(invalid="ignore"):
        dup_sorted[:, 1:] = np.isfinite(ts[:, 1:]) & ((ts[:, 1:] - ts[:, :-1]) < 1e-6)
    dup = np.zeros_like(valid)
    np.put_along_axis(dup, order, dup_sorted, axis=1)
    valid &= ~dup
    e = np.stack([np.cos(t), np.sin(t)], axis=2)
    xy = ctr[:, None, :] + sk[:, None, None] * (e @ m0.T)
    valid &= (np.abs(xy[:, :, 0]) <= _BOX_KM) & (np.abs(xy[:, :, 1]) <= _BOX_KM)
    return xy, valid


def _polish(p0, tx, rx, range_sum, w):
    """Position (altitude free) minimising the Huber cost of the delay residuals.

    Damped Gauss-Newton with Huber reweighting, the same loss the LM uses.
    With three nodes the system is square and this lands on the exact point.
    """
    p = np.array(p0, dtype=float)
    wd = w / _SIG_D_KM

    def _resid(q):
        usum, d = _unit_sum(q, tx, rx)
        return (d - range_sum) * wd, -usum * wd[:, None]

    def _cost(r):
        a = np.abs(r)
        return float(np.sum(np.where(a <= 1.0, 0.5 * r * r, a - 0.5)))

    r, jac = _resid(p)
    cost = _cost(r)
    mu = 1e-4
    for _ in range(15):
        hw = np.minimum(1.0, 1.0 / np.maximum(np.abs(r), 1e-12))
        jw = jac * np.sqrt(hw)[:, None]
        rw = r * np.sqrt(hw)
        hess = jw.T @ jw
        grad = jw.T @ rw
        improved = done = False
        for _try in range(6):
            try:
                step = -np.linalg.solve(hess + mu * np.diag(np.diag(hess) + 1e-12), grad)
            except np.linalg.LinAlgError:
                mu *= 10
                continue
            q = p + step
            q[2] = min(_Z_MAX_KM, max(_Z_MIN_KM, q[2]))
            r2, jac2 = _resid(q)
            c2 = _cost(r2)
            if c2 <= cost:
                done = (cost - c2) < 1e-12 * max(1.0, cost) or float(np.linalg.norm(step)) < 1e-6
                p, r, jac, cost, improved = q, r2, jac2, c2, True
                mu = max(mu / 5.0, 1e-9)
                break
            mu *= 8.0
        if not improved or done:
            break
    return p


def _velocity_fit(p, tx, rx, k, f_meas, w, v_seed):
    """Velocity [ve, vn, vu] m/s at a fixed position, and the Doppler residuals (Hz).

    Doppler is linear in velocity once position is fixed, so this is a linear
    least-squares solve: ridge toward level flight and (weakly) the
    association's velocity seed, Huber reweighting, and the LM's own
    +-300 / +-20 m/s box applied as a one-pass active set.
    """
    usum, _ = _unit_sum(p, tx, rx)
    g = usum * (k * 1e-3)[:, None]  # Hz per m/s
    wf = w / _SIG_F_HZ
    lam = np.diag([1.0 / _SIG_VH_MS**2, 1.0 / _SIG_VH_MS**2, 1.0 / _SIG_VZ_MS**2])
    prior = np.array([v_seed[0], v_seed[1], 0.0])
    hi = np.array([_V_BOUND_MS, _V_BOUND_MS, _VZ_BOUND_MS])
    hw = np.ones(len(f_meas))
    v = prior.copy()
    for _ in range(4):
        sw = wf * np.sqrt(hw)
        aw = g * sw[:, None]
        normal = aw.T @ aw + lam
        rhs = aw.T @ (f_meas * sw) + lam @ prior
        v = np.linalg.solve(normal, rhs)
        fixed = np.abs(v) > hi
        if fixed.any():  # clamp the offenders, re-solve the rest
            v = np.clip(v, -hi, hi)
            free = ~fixed
            if free.any():
                v[free] = np.linalg.solve(
                    normal[np.ix_(free, free)], rhs[free] - normal[np.ix_(free, fixed)] @ v[fixed]
                )
                v = np.clip(v, -hi, hi)
        r = (f_meas - g @ v) * wf
        hw_new = np.minimum(1.0, 1.0 / np.maximum(np.abs(r), 1e-12))
        if np.max(np.abs(hw_new - hw)) < 1e-3:
            break
        hw = hw_new
    return v, f_meas - g @ v


def _refine(p0, support, geo, v_seed, delay_gate_us, doppler_gate_hz):
    """Exact position on a support set, dropping nodes until delay and Doppler both fit.

    Returns (node indices, position, velocity, cost) or None when fewer than
    three nodes survive.  A set of exactly three that fails either test is not
    whittled further: with no redundancy left there is no telling which of the
    three is the stranger.
    """
    tx, rx, k, range_sum, fd, w = geo
    idx = list(support)
    p = np.array(p0, float)
    for _ in range(len(idx)):
        if len(idx) < 3:
            return None
        sel = np.array(idx)
        p = _polish(p, tx[sel], rx[sel], range_sum[sel], w[sel])
        if not (_Z_MIN_KM < p[2] <= _ALT_MAX_KM):
            return None
        _, d = _unit_sum(p, tx[sel], rx[sel])
        dres = np.abs(d - range_sum[sel]) / C_KM_US
        worst = int(np.argmax(dres))
        if dres[worst] > delay_gate_us:
            if len(idx) == 3:
                return None
            idx.pop(worst)
            continue
        v, fres = _velocity_fit(p, tx[sel], rx[sel], k[sel], fd[sel], w[sel], v_seed)
        fabs = np.abs(fres)
        worst = int(np.argmax(fabs))
        if fabs[worst] > doppler_gate_hz:
            if len(idx) == 3:
                return None
            idx.pop(worst)
            continue
        if math.hypot(v[0], v[1]) > _V_MAX_MS:
            return None  # no plausible velocity explains these Dopplers
        cost = float(np.sum((dres / 0.5) ** 2) + np.sum((fabs / 4.0) ** 2) + (v[2] / _SIG_VZ_MS) ** 2)
        return idx, p, v, cost
    return None


def select_crosscheck(
    s_in: dict,
    node_cfgs: dict,
    pool_node_ids=(),
    delay_gate_us: float = 3.0,
    doppler_gate_hz: float = 60.0,
    min_widen: int = 4,
) -> dict | None:
    """Production hypothesis stage — see module docstring for the contract."""
    if not isinstance(s_in, dict) or not isinstance(node_cfgs, dict):
        return None
    guess = s_in.get("initial_guess")
    guess = guess if isinstance(guess, dict) else {}
    lat, lon = _finite(guess.get("lat")), _finite(guess.get("lon"))
    if lat is None or lon is None:
        return None
    try:
        with np.errstate(all="ignore"):  # an overflow is handled below and in _select, not warned about
            return _select(s_in, node_cfgs, (lat, lon, 0.0), pool_node_ids, delay_gate_us, doppler_gate_hz, min_widen)
    except np.linalg.LinAlgError:
        # Finite inputs of absurd magnitude (a weight of 1e9, say) can leave a
        # solve singular.  That is no verdict either way: abstain.
        return None


def _select(s_in, node_cfgs, ref, pool_node_ids, delay_gate_us, doppler_gate_hz, min_widen):
    """The stage itself, about ``ref`` (the association guess as lat, lon, 0)."""
    tx, rx, k, baseline, range_sum, fd, w, nids = _geometry(ref, s_in, node_cfgs)
    n = len(nids)
    if n < 3 or len(set(nids)) != n:
        return None
    pool = set(pool_node_ids or ())
    core = [i for i in range(n) if nids[i] not in pool]
    v0 = s_in.get("initial_velocity")
    v0 = v0 if isinstance(v0, dict) else {}
    v_seed = (_finite(v0.get("vel_east_ms"), 0.0), _finite(v0.get("vel_north_ms"), 0.0))
    scan_gate_us = max(_SCAN_GATE_FLOOR_US, float(delay_gate_us))

    # Generator pairs: the input's own nodes only, best-conditioned first
    # (horizontal delay gradients most nearly perpendicular at mid altitude).
    usum, _ = _unit_sum(np.array([0.0, 0.0, 6.0]), tx, rx)
    gh = usum[:, :2] / np.maximum(np.linalg.norm(usum[:, :2], axis=1), 1e-9)[:, None]
    pairs = sorted(
        ((abs(gh[i, 0] * gh[j, 1] - gh[i, 1] * gh[j, 0]), i, j) for a, i in enumerate(core) for j in core[a + 1 :]),
        reverse=True,
    )[:_MAX_PAIRS]

    cands = []  # (support size, delay misfit, support indices, position)
    for _cond, i, j in pairs:
        ij = [i, j]
        xy, valid = _curve_crossings(tx[ij], rx[ij], baseline[ij], range_sum[ij], _ALT_LADDER_KM)
        hh, rr = np.nonzero(valid)
        if not len(hh):
            continue
        pts = np.column_stack([xy[hh, rr, 0], xy[hh, rr, 1], _ALT_LADDER_KM[hh]])
        d = np.linalg.norm(tx[None] - pts[:, None, :], axis=2) + np.linalg.norm(rx[None] - pts[:, None, :], axis=2)
        dres = np.abs(d - range_sum[None]) / C_KM_US
        sup = dres <= scan_gate_us
        sup[:, ij] = True
        cnt = sup.sum(axis=1)
        for m in np.nonzero(cnt >= 3)[0]:
            misfit = float(np.sum(np.where(sup[m], dres[m], 0.0) ** 2))
            cands.append((int(cnt[m]), misfit, tuple(np.nonzero(sup[m])[0].tolist()), pts[m]))
    cands.sort(key=lambda c: (-c[0], c[1]))

    geo = (tx, rx, k, range_sum, fd, w)
    best = None
    tried: list[tuple] = []
    for cnt, _misfit, support, p0 in cands:
        if best is not None and cnt <= len(best[0]):
            break  # sorted by size: nothing left can beat the set already confirmed
        if any(support == s2 and np.linalg.norm(p0 - q) < _MIN_SEP_KM for s2, q in tried):
            continue  # the same solution, one ladder rung along
        if len(tried) >= _MAX_REFINE:
            break
        tried.append((support, p0))
        got = _refine(p0, support, geo, v_seed, float(delay_gate_us), float(doppler_gate_hz))
        if got is None:
            continue
        if best is None or len(got[0]) > len(best[0]) or (len(got[0]) == len(best[0]) and got[3] < best[3]):
            best = got

    input_ids = sorted(nids[i] for i in core)
    selection = {
        "outcome": "no_agreement",
        "node_ids": [],
        "input_node_ids": input_ids,
        "pool_node_ids": sorted(nids[i] for i in range(n) if i not in core),
        "dropped_node_ids": [],
        "adopted_node_ids": [],
        "n_pairs": len(pairs),
        "n_candidates": len(cands),
        "delay_gate_us": float(delay_gate_us),
        "doppler_gate_hz": float(doppler_gate_hz),
    }
    if best is None or not any(i in core for i in best[0]):
        # A set made only of pool nodes says nothing about this input.
        return selection

    idx, p, v, _cost = best
    kept = {nids[i] for i in idx}
    usum_all, d_all = _unit_sum(p, tx, rx)
    delay_res = (range_sum - d_all) / C_KM_US
    doppler_res = fd - (usum_all * (k * 1e-3)[:, None]) @ v
    if not np.isfinite(np.concatenate([p, v, delay_res, doppler_res])).all():
        return None  # the arithmetic overflowed somewhere: abstain rather than report NaN
    lat, lon, _alt_m = _enu_km_to_lla(p[0], p[1], p[2], *ref)
    selection.update(
        {
            "outcome": "pair_uncorroborated" if len(core) == 2 and len(idx) < int(min_widen) else "agreed",
            "node_ids": sorted(kept),
            "dropped_node_ids": sorted(set(input_ids) - kept),
            "adopted_node_ids": sorted(kept & pool),
            "lat": float(lat),
            "lon": float(lon),
            "alt_km": float(p[2]),
            "speed_ms": float(math.hypot(v[0], v[1])),
            "node_residuals": {
                nids[i]: [round(float(delay_res[i]), 3), round(float(doppler_res[i]), 2)] for i in range(n)
            },
            "max_delay_res_us": float(np.max(np.abs(delay_res[idx]))),
            "max_doppler_res_hz": float(np.max(np.abs(doppler_res[idx]))),
        }
    )
    return selection
