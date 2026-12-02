"""Race mission (PyAVD: Models/Performance/Mission.py and Segments.py).

PyAVD chains the mass at the end of each segment (M_segments) and gets each step from a fuel
fraction or Breguet. A hybrid racer's hover and race legs are set by power and time, so each
segment here burns  P_shaft / (eta_drive * eta_fuel_dc * LHV)  and the mass chain is integrated.
The accumulator covers demand above continuous power and is recharged from the surplus below it.
"""
from dataclasses import dataclass
import numpy as np
from . import trim
from .skyracer import LB, HP
from .state import RHO0


@dataclass
class Segment:
    name: str
    minutes: float
    kind: str                 # "hover" | "vclimb" | "level" | "power"
    value: float = 0.0        # fpm for vclimb, mph for level, hp for power
    turn_frac: float = 0.0    # share of a level segment flown in a sustained turn
    turn_g: float = 2.0


def race_profile(pace_mph, race_min, turn_frac=0.0, turn_g=2.0, lap_min=1.0):
    return [Segment("Lift-off and hover", 0.5, "hover"),
            Segment("Vertical climb, 500 ft/min", 0.4, "vclimb", 500),
            Segment("Transition", 0.33, "power", -1),                 # -1: continuous power
            Segment("Race", race_min, "level", pace_mph, turn_frac, turn_g),
            Segment("Plus one lap", lap_min, "level", pace_mph, turn_frac, turn_g),
            Segment("Return and hover to land", 1.0, "hover")]


class PowerMap:
    """Power required against weight for one segment kind, interpolated (trim is the slow part)."""
    def __init__(self, ac, rho=RHO0):
        self.ac, self.rho, self._c = ac, rho, {}

    def __call__(self, kind, value, w_lb, n=1.0):
        key = (kind, round(value, 3), round(n, 3))
        if key not in self._c:
            ws = np.linspace(0.80 * self.ac.race_lb - 300, 1.02 * self.ac.race_lb, 5)
            f = {"hover": lambda w: trim.hover(self.ac, w, self.rho)["P"],
                 "vclimb": lambda w: trim.climb_vertical(self.ac, value, w, self.rho),
                 "level": lambda w: (lambda s: s["P"] if s else np.nan)(trim.level(self.ac, value, w, self.rho, n))}[kind]
            self._c[key] = (ws, np.array([f(w) for w in ws]))
        return float(np.interp(w_lb, *self._c[key]))


def fly(ac, segments, rho=RHO0, dt=10.0, reserve_frac=0.06, pmap=None):
    """Integrate the mass chain. Returns rows per segment and a summary.
    reserve_frac: PyAVD holds 6 % back at the end of the mission; here it is 6 % of the propane."""
    pp = ac.powerplant; pmap = pmap or PowerMap(ac, rho)
    w = ac.race_lb; fuel = ac.fuel_lb * LB; soc = pp.acc_kwh; rows = []; ok = True; why = ""
    for sg in segments:
        t = 0.0; f0 = fuel; pk = 0.0; e_h = 0.0; soc_min = soc
        while t < sg.minutes * 60 - 1e-9:
            h = min(dt, sg.minutes * 60 - t)
            if sg.kind == "power":
                p = pp.p_cont_hp if sg.value < 0 else sg.value
            elif sg.kind == "level" and sg.turn_frac > 0:
                p = (1 - sg.turn_frac) * pmap("level", sg.value, w) + sg.turn_frac * pmap("level", sg.value, w, sg.turn_g)
                pk = max(pk, pmap("level", sg.value, w, sg.turn_g))
            else:
                p = pmap(sg.kind, sg.value, w)
            if not np.isfinite(p):
                ok, why = False, f"{sg.name}: cannot trim"; p = pp.p_burst_hp
            pk = max(pk, p)
            if p > pp.p_cont_hp:                              # accumulator makes up the difference
                gen = pp.p_cont_hp; soc -= (p - gen) * HP / pp.eta_drive * h / 3.6e6
                if p > pp.p_burst_hp + 1e-6: ok, why = False, f"{sg.name}: needs {p:.0f} hp, above burst"
            else:                                             # surplus recharges it, 50C limit
                chg = min(pp.p_cont_hp - p, pp.acc_hp, (pp.acc_kwh - soc) * 3.6e6 / h / HP)
                gen = p + chg; soc += chg * HP * h / 3.6e6
            if soc < 0: ok, why = False, f"{sg.name}: accumulator empty"; soc = 0.0
            burn = pp.fuel_kg_s(gen) * h
            fuel -= burn; w -= burn / LB; e_h += p * h; t += h; soc_min = min(soc_min, soc)
        rows.append(dict(segment=sg.name, minutes=sg.minutes, mean_hp=e_h / (sg.minutes * 60), peak_hp=pk,
                         fuel_lb=(f0 - fuel) / LB, end_lb=w, soc_min_kwh=soc_min))
    reserve = reserve_frac * ac.fuel_lb
    if fuel / LB < reserve - 1e-6 and ok:
        ok, why = False, "propane below reserve"
    return rows, dict(ok=ok, why=why, fuel_left_lb=fuel / LB, reserve_lb=reserve, end_lb=w,
                      fuel_fraction=(ac.fuel_lb - fuel / LB) / ac.race_lb)


def max_pace(ac, race_min, turn_frac=0.0, turn_g=2.0, rho=RHO0, pmap=None):
    """Fastest constant pace (mph) that finishes race_min + one lap with the reserve intact."""
    pmap = pmap or PowerMap(ac, rho)
    good = lambda v: fly(ac, race_profile(v, race_min, turn_frac, turn_g), rho, 20.0, pmap=pmap)[1]["ok"]
    lo, hi = 70.0, 200.0
    if not good(lo): return 0.0
    for _ in range(11):
        mid = 0.5 * (lo + hi)
        if good(mid): lo = mid
        else: hi = mid
    return lo


def endurance_min(ac, pace_mph, turn_frac=0.0, turn_g=2.0, rho=RHO0, pmap=None):
    """Race minutes available at a constant pace (before the extra lap), reserve intact."""
    pmap = pmap or PowerMap(ac, rho)
    good = lambda m: fly(ac, race_profile(pace_mph, m, turn_frac, turn_g), rho, 20.0, pmap=pmap)[1]["ok"]
    lo, hi = 0.0, 240.0
    if not good(1.0): return 0.0
    for _ in range(12):
        mid = 0.5 * (lo + hi)
        if good(mid): lo = mid
        else: hi = mid
    return lo
