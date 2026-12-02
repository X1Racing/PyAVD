"""PyAVD applied to the X1 SkyRacer (X1 Racing, Project MAXIMUM BOOST).

PyAVD's conceptual-design flow (components -> mass and CG, flight state, segments -> mission,
constraint diagram, stability) rebuilt for a series-hybrid, ducted-fan, powered-lift racer.
Plain numpy; no gpkit. Design data: github.com/projectmaximumboost/x1skyracer (branch alpha).
"""
from .skyracer import SkyRacer, Powerplant            # noqa: F401
from .state import State                              # noqa: F401
