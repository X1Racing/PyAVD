"""Trimmed power required (PyAVD: the drag / thrust side of Performance.py and Segments.py).

A port of the SkyRacer repo's own longitudinal trim (X1_SkyRacer_FanTilt/ptilt.py, split.py, trim2.py):
split front / rear wings, forward-flight lift ducts by momentum theory with Glauert inflow, momentum
pushers that pay for turning the flow. Level flight, forces and pitch moment balanced, pitch chosen
for minimum power. `n` is a load factor: a sustained n-g turn is flown as level flight at n x weight.
"""
import math
import numpy as np
from .skyracer import SkyRacer, LBF, HP, MPH
from .state import State, RHO0


def _rot(v, a):
    c, s = math.cos(a), math.sin(a)
    return (c * v[0] - s * v[1], s * v[0] + c * v[1])


def _m2(r, f):                      # nose-up moment of force f at arm r (x fwd, z up)
    return r[0] * f[1] - r[1] * f[0]


def _cl(ac, a_deg):
    r = math.radians(a_deg)
    lin = lambda d: ac.cl0 + ac.cla * math.radians(d)
    if abs(a_deg) <= 14:
        return lin(a_deg)
    if abs(a_deg) >= 30:
        return 0.95 * math.sin(2 * r)
    s = math.copysign(1, a_deg)
    return lin(14 * s) * (30 - abs(a_deg)) / 16 + 0.95 * math.sin(2 * r) * (abs(a_deg) - 14) / 16


def duct_power(ac, T, V, tilt, rho=RHO0):
    """Shaft power (W) of one coaxial lift duct: thrust T (N), disk tilted `tilt` rad forward of the
    flight-path normal. Reduces to the hover figure-of-merit formula at V = 0."""
    if T <= 0:
        return 0.0
    G, A = ac.duct_gain, ac.a_lift
    Vn, Vt = V * math.sin(tilt), V * math.cos(tilt)
    v = math.sqrt(T / G / (2 * rho * A))
    for _ in range(60):
        v = 0.5 * v + 0.5 * T / G / (2 * rho * A * math.sqrt(Vt * Vt + (Vn + v) ** 2))
    return max(ac.coax_loss / ac.fm * ((T / G) * v + T * Vn), 0.0)


def _arms(ac):
    b = lambda y, z: (-(y - ac.cg_y), z - ac.cg_z)
    yc = (ac.s_f * (ac.duct_yf - ac.chord_f / 4) + ac.s_r * (ac.duct_yr - ac.chord_r / 4)) / ac.s_ref
    return dict(F=b(ac.duct_yf, ac.duct_zf), R=b(ac.duct_yr, ac.duct_zr), P=b(ac.pusher_y, ac.pusher_z),
                WF=b(ac.duct_yf - ac.chord_f / 4, ac.duct_zf), WR=b(ac.duct_yr - ac.chord_r / 4, ac.duct_zr - 0.01),
                A=b(yc, 0.85))


def solve(ac, V, th, w_lb, rho=RHO0, n=1.0):
    """Trim at airspeed V (m/s) and body pitch th (deg). Returns a dict, or None if it cannot be flown."""
    Wn = w_lb * LBF * n
    t = math.radians(th); q = 0.5 * rho * V * V; r = _arms(ac)
    aF = th + ac.inc_f; clF = _cl(ac, aF)
    eps = ac.downwash * math.degrees(2 * clF / (math.pi * ac.ar_f))
    aR = th + ac.inc_r - eps; clR = _cl(ac, aR)
    LF, LR = q * ac.s_f * clF, q * ac.s_r * clR
    D = q * ac.cda_total + q * ac.s_ref * 2.5 * math.sin(math.radians(th + 5)) ** 2
    Ma = (_m2(_rot(r["WF"], t), (0, LF)) + _m2(_rot(r["WR"], t), (0, LR))
          + q * (ac.s_f * ac.chord_f + ac.s_r * ac.chord_r) * ac.wing_scale * ac.cm0 + _m2(_rot(r["A"], t), (-D, 0)))
    dR = math.radians(ac.cant_r)
    eF, eR = _rot((0, 1.0), t), _rot((math.sin(dR), math.cos(dR)), t)
    eP = _rot((math.cos(math.radians(ac.pusher_tilt)), math.sin(math.radians(ac.pusher_tilt))), t)
    rF, rR, rP = _rot(r["F"], t), _rot(r["R"], t), _rot(r["P"], t)
    a11, a12, a21, a22 = eF[1], eR[1], _m2(rF, eF), _m2(rR, eR)
    det = a11 * a22 - a12 * a21

    def resid(ve):
        md = rho * ac.a_push * ve
        Fp = (2 * md * (ve * eP[0] - V), 2 * md * ve * eP[1])
        b1, b2 = Wn - LF - LR - Fp[1], -(Ma + _m2(rP, Fp))
        TF, TR = (b1 * a22 - a12 * b2) / det, (a11 * b2 - a21 * b1) / det
        return TF * eF[0] + TR * eR[0] + Fp[0] - D, TF, TR, Fp, md

    lo, hi = 0.0, 300.0
    if resid(hi)[0] < 0:
        return None
    if resid(lo)[0] > 0:            # ducts alone already overcome drag at this pitch: not a trim point
        return None
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        if resid(mid)[0] < 0: lo = mid
        else: hi = mid
    _, TF, TR, Fp, md = resid(hi)
    cap = 2 * 2 * ac.lift_cap_lbf * LBF
    Tp = math.hypot(*Fp) / 2 / LBF
    if min(TF, TR) < 0 or max(TF, TR) > cap or Tp > ac.pusher_cap_lbf:
        return None
    Pp = 2 * 0.5 * md * max(hi * hi - V * V, 0.0) / ac.eta_pusher
    Pl = 2 * duct_power(ac, TF / 2, V, -t, rho) + 2 * duct_power(ac, TR / 2, V, dR - t, rho)
    return dict(P=(Pl + Pp) / HP, P_lift=Pl / HP, P_push=Pp / HP, th=th, TF=TF / LBF, TR=TR / LBF, Tp=Tp,
                LF=LF / LBF, LR=LR / LBF, D=D / LBF, V=V)


def level(ac, v_mph, w_lb=None, rho=RHO0, n=1.0):
    """Minimum-power trim at v_mph. None if no feasible pitch."""
    w_lb = w_lb or ac.race_lb
    V = v_mph / MPH
    best = None
    for th in np.arange(-14, 12.01, 0.5):
        s = solve(ac, V, th, w_lb, rho, n)
        if s and (best is None or s["P"] < best["P"]): best = s
    if best is None:
        return None
    for th in np.arange(best["th"] - 0.4, best["th"] + 0.41, 0.1):
        s = solve(ac, V, th, w_lb, rho, n)
        if s and s["P"] < best["P"]: best = s
    return best


def hover(ac, w_lb=None, rho=RHO0, n=1.0):
    """Hover with the pushers idling: the canted rear ducts set a nose-up pitch. n scales thrust (T/W)."""
    w_lb = w_lb or ac.race_lb
    Wn = w_lb * LBF * n; r = _arms(ac); dR = math.radians(ac.cant_r)

    def bal(t):
        eF, eR = _rot((0, 1.0), t), _rot((math.sin(dR), math.cos(dR)), t)
        a11, a12, a21, a22 = eF[1], eR[1], _m2(_rot(r["F"], t), eF), _m2(_rot(r["R"], t), eR)
        det = a11 * a22 - a12 * a21
        TF, TR = Wn * a22 / det, -a21 * Wn / det
        return TF * eF[0] + TR * eR[0], TF, TR

    lo, hi = 0.0, math.radians(15)
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        if bal(mid)[0] < 0: hi = mid
        else: lo = mid
    _, TF, TR = bal(lo)
    P = (2 * duct_power(ac, TF / 2, 0, 0, rho) + 2 * duct_power(ac, TR / 2, 0, 0, rho)) / HP
    cap = 4 * ac.lift_cap_lbf
    return dict(P=P, th=math.degrees(lo), TF=TF / LBF, TR=TR / LBF, ok=max(TF, TR) / LBF <= cap,
                thrust_margin=min(cap / (TF / LBF), cap / (TR / LBF)))


def climb_vertical(ac, fpm, w_lb=None, rho=RHO0):
    """Axial climb at fpm, same thrust split as the hover."""
    h = hover(ac, w_lb, rho); Vc = fpm * 0.00508
    P = 2 * duct_power(ac, h["TF"] * LBF / 2, Vc, math.pi / 2, rho) + 2 * duct_power(ac, h["TR"] * LBF / 2, Vc, math.pi / 2, rho)
    return P / HP


def vmax(ac, p_hp, w_lb=None, rho=RHO0, n=1.0):
    """Highest level speed (mph) on p_hp at the fans."""
    lo, hi = 60.0, 260.0
    f = lambda v: (lambda s: s is not None and s["P"] <= p_hp)(level(ac, v, w_lb, rho, n))
    if not f(lo):
        return 0.0
    for _ in range(14):
        mid = 0.5 * (lo + hi)
        if f(mid): lo = mid
        else: hi = mid
    return lo


def max_weight(fn, p_hp, lo=2500.0, hi=7000.0):
    """Heaviest weight (lb) at which fn(w) -> hp (or None) stays within p_hp."""
    ok = lambda w: (lambda p: p is not None and p <= p_hp)(fn(w))
    if not ok(lo): return 0.0
    if ok(hi): return hi
    for _ in range(18):
        mid = 0.5 * (lo + hi)
        if ok(mid): lo = mid
        else: hi = mid
    return lo
