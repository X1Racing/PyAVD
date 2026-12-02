"""Constraint diagram (PyAVD: the T/W against W/S diagram in diagrams/constraint.png).

A fixed-wing design picks thrust-to-weight and wing loading. The X1 rule book fixes the lift-disc
area (four 44 in ducts), so disc loading is just weight, and the series hybrid makes power, not
thrust, the thing that runs out. The diagram is therefore power required against race weight, with
the generator's continuous, burst and one-cylinder-out lines as the limits.
"""
import numpy as np
from . import trim
from .state import State


def curves(ac, weights):
    hot = State(0, 20).rho           # 35 C day at sea level
    P = lambda s: s["P"] if s else np.nan
    c = {"Hover": [trim.hover(ac, w)["P"] for w in weights],
         "Hover, 35 °C day": [trim.hover(ac, w, hot)["P"] for w in weights],
         "Thrust 1.5 × weight": [trim.hover(ac, w, n=1.5)["P"] for w in weights],
         "150 mph level": [P(trim.level(ac, 150, w)) for w in weights],
         "150 mph, 2 g turn": [P(trim.level(ac, 150, w, n=2.0)) for w in weights],
         "175 mph level": [P(trim.level(ac, 175, w)) for w in weights]}
    return {k: np.array(v, float) for k, v in c.items()}


def limits(ac):
    """Heaviest race weight (lb) that meets each constraint on each power line."""
    pp = ac.powerplant; hot = State(0, 20).rho
    P = lambda s: s["P"] if s else None
    fns = {"Hover": lambda w: trim.hover(ac, w)["P"],
           "Hover, 35 °C day": lambda w: trim.hover(ac, w, hot)["P"],
           "Thrust 1.5 × weight": lambda w: trim.hover(ac, w, n=1.5)["P"],
           "150 mph level": lambda w: P(trim.level(ac, 150, w)),
           "150 mph, 2 g turn": lambda w: P(trim.level(ac, 150, w, n=2.0)),
           "175 mph level": lambda w: P(trim.level(ac, 175, w))}
    lines = {"one cylinder out": pp.cylinders_out_hp(1), "continuous": pp.p_cont_hp, "burst": pp.p_burst_hp}
    return {k: {ln: trim.max_weight(f, p) for ln, p in lines.items()} for k, f in fns.items()}
