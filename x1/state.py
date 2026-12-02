"""Flight state (PyAVD: Models/Performance/State.py). ISA atmosphere, no external packages."""
from dataclasses import dataclass

RHO0 = 1.225


@dataclass
class State:
    alt_m: float = 0.0      # pressure altitude
    dT: float = 0.0         # temperature offset from ISA (K)

    @property
    def T(self):
        return 288.15 - 0.0065 * self.alt_m + self.dT

    @property
    def rho(self):
        p = 101325.0 * ((288.15 - 0.0065 * self.alt_m) / 288.15) ** 5.25588
        return p / (287.053 * self.T)

    @property
    def sigma(self):
        return self.rho / RHO0
