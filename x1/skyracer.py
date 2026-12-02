"""The X1 SkyRacer as PyAVD components (PyAVD: Models/Components/Aircraft.py).

Every number is from the X1 SkyRacer repo (projectmaximumboost/x1skyracer, branch alpha, Nov 2026)
unless it is marked ASSUMED. Model axes follow that repo: x to the left, y aft, z up, metres.
"""
from dataclasses import dataclass, field
import math

IN, LB, LBF, HP, MPH = 0.0254, 0.45359237, 4.44822, 745.7, 2.23694


@dataclass
class Component:
    """One mass item. PyAVD gives every component M, x_cg and z_cg; so does this."""
    name: str
    lb: float
    y: float = 0.0          # model y (aft +), m
    z: float = 0.0          # model z (up +), m
    source: str = ""


@dataclass
class Powerplant:
    """OPFPLG series-hybrid power plant + LTO accumulator."""
    p_cont_hp: float = 1500.0      # continuous, compared with fan shaft power as the SkyRacer repo does
    p_burst_hp: float = 1913.0     # generator + accumulator
    eta_fuel_dc: float = 0.462     # fuel to DC link, 1,500 hp lightweight build cycle model
    eta_drive: float = 1.0         # DC link to fan shaft. Repo convention is 1.0; real drives are ~0.94
    lhv: float = 46.35e6           # propane lower heating value, J/kg
    acc_kwh: float = 7.5           # LTO accumulator
    acc_c: float = 50.0            # charge / discharge rate
    cylinders: int = 3
    package_kg: float = 847.0      # engine + air path + electronics + cooling + LTO pack (lightweight build)

    @property
    def acc_hp(self):
        return self.acc_kwh * self.acc_c * 1000 / HP

    def cylinders_out_hp(self, n_out=1):
        return self.p_cont_hp * (self.cylinders - n_out) / self.cylinders

    def fuel_kg_s(self, gen_shaft_hp):
        """Propane burned to deliver gen_shaft_hp at the fans from the generator."""
        return gen_shaft_hp * HP / self.eta_drive / self.eta_fuel_dc / self.lhv


@dataclass
class SkyRacer:
    # ---- rule book v1.0 -------------------------------------------------------------------
    span_max: float = 15.5 * 12 * IN           # 3.2
    lift_duct_id: float = 44 * IN              # 3.6.4, 4 ducts, coaxial pair in each
    fuel_lb: float = 200.0                     # 3.3 propane
    ballast_lb: float = 500.0                  # 3.3 in the seats
    mtow_rec_lb: float = 3500.0                # 3.3 recommended, ready to race
    race_min: tuple = (22.0, 44.0)             # race duration range, plus one lap
    # ---- geometry, x1_skyracer_blender.py ---------------------------------------------------
    duct_wall: float = 0.080                   # DUCT_R1 - DUCT_R0
    duct_yf: float = -1.50
    duct_yr: float = 1.20
    duct_zf: float = 0.48
    duct_zr: float = 0.96
    pusher_bore_r: float = 0.33                # FWD_R0 (26 in bore as modelled; rule max is 36 in)
    pusher_y: float = 2.271
    pusher_z: float = 0.80
    pusher_tilt: float = 10.0                  # deg, exhaust below body axis
    cant_r: float = 10.0                       # deg, rear lift ducts canted forward
    inc_f: float = 5.0                         # mean front wing incidence, deg
    inc_r: float = 4.0                         # mean rear wing incidence, deg (stub +9, twisted panel)
    wing_root_f: float = 0.30
    wing_root_r: float = 0.15
    chord_f: float = 1.00
    chord_r: float = 1.10
    # ---- mass, FAN_TILT_RESULTS.md ----------------------------------------------------------
    dry_lb: float = 2800.0
    cg_y: float = 0.168
    cg_z: float = 0.661
    # ---- aero and fan models, same as the flight-sim kit ------------------------------------
    cda: float = 1.80 - 0.004                  # m2, short pusher ducts
    cl0: float = 0.25
    cla: float = 3.5                           # per rad
    cm0: float = -0.07
    downwash: float = 0.25                     # share of front-wing downwash seen by the rear wing
    fm: float = 0.75
    duct_gain: float = 1.13
    coax_loss: float = 1.12
    eta_pusher: float = 0.75
    lift_cap_lbf: float = 1000.0               # per lift fan
    pusher_cap_lbf: float = 600.0              # per pusher
    wing_scale: float = 1.0                    # chord multiplier for the wing-loading trade
    scale_wing_drag: float = 0.006             # ASSUMED extra CdA per m2 of added wing area (both sides wetted)
    powerplant: Powerplant = field(default_factory=Powerplant)

    # ---- derived ---------------------------------------------------------------------------
    @property
    def duct_r(self): return self.lift_duct_id / 2 - 0.0005
    @property
    def a_lift(self): return math.pi * self.duct_r ** 2                 # one duct, m2
    @property
    def a_push(self): return math.pi * self.pusher_bore_r ** 2
    @property
    def ring_in(self): return self.span_max / 2 - 2 * (self.duct_r + self.duct_wall) - 0.002
    @property
    def s_f(self): return 2 * (self.ring_in - self.wing_root_f) * self.chord_f * self.wing_scale
    @property
    def s_r(self): return 2 * (self.ring_in - self.wing_root_r) * self.chord_r * self.wing_scale
    @property
    def s_ref(self): return self.s_f + self.s_r
    @property
    def ar_f(self): return (2 * self.ring_in) ** 2 / self.s_f
    @property
    def cda_total(self):
        base = SkyRacer.s_f.fget(self) / self.wing_scale + SkyRacer.s_r.fget(self) / self.wing_scale
        return self.cda + self.scale_wing_drag * 2 * (self.s_ref - base)
    @property
    def race_lb(self): return self.dry_lb + self.fuel_lb + self.ballast_lb
    @property
    def disc_area_ft2(self): return 4 * self.a_lift * 10.7639
    def disc_loading(self, w_lb=None): return (w_lb or self.race_lb) / self.disc_area_ft2
    def wing_loading(self, w_lb=None): return (w_lb or self.race_lb) / (self.s_ref * 10.7639)

    # ---- PyAVD "Dry Mass" / "Total Mass" / CG constraints, as plain sums ---------------------
    def components(self):
        pk = self.powerplant.package_kg / LB
        rest = self.dry_lb - pk
        return [
            Component("OPFPLG package (engine, air path, electronics, cooling, LTO pack)", pk, 0.55, 0.60,
                      "X1_SkyRacer_PowerOpfplg1500/README.md"),
            Component("Everything else dry (airframe, 10 fan units, tanks, gear, avionics)", rest,
                      *self._rest_cg(pk, rest), "dry weight minus package"),
            Component("Propane", self.fuel_lb, -0.15, 0.40, "rule 3.3; sponson tanks"),
            Component("Ballast in the seats", self.ballast_lb, -0.865, 0.616, "rule 3.3; cockpit25 seats"),
        ]

    def _rest_cg(self, pk, rest):
        """Place the remainder so the race CG matches the SkyRacer repo's (0.168, 0.661)."""
        w = self.race_lb
        y = (self.cg_y * w - pk * 0.55 - self.fuel_lb * -0.15 - self.ballast_lb * -0.865) / rest
        z = (self.cg_z * w - pk * 0.60 - self.fuel_lb * 0.40 - self.ballast_lb * 0.616) / rest
        return y, z

    def mass_cg(self, fuel_frac=1.0, ballast_frac=1.0):
        m = y = z = 0.0
        for c in self.components():
            k = fuel_frac if c.name == "Propane" else ballast_frac if c.name.startswith("Ballast") else 1.0
            m += c.lb * k; y += c.lb * k * c.y; z += c.lb * k * c.z
        return m, y / m, z / m
