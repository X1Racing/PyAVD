# PyAVD applied to the X1 SkyRacer

This fork runs the [X1 SkyRacer](https://github.com/projectmaximumboost/x1skyracer) (X1 Racing,
Project MAXIMUM BOOST) through PyAVD's conceptual-design flow. Results: [`RESULTS.md`](RESULTS.md).

```bash
python3 -m x1.run                       # from the repo root; numpy + matplotlib only
python3 -m pytest tests/test_x1.py
```

## What carried over from PyAVD, and what had to change

PyAVD sizes a business jet. The SkyRacer is a two-seat, series-hybrid, ducted-fan flying car built to
a rule book, so the flow is kept and the physics under it is replaced.

| PyAVD | Here | What changed |
|---|---|---|
| `Components/Aircraft.py`: dry mass, total mass and CG as sums over components | `skyracer.py` | Same sums. Components are the OPFPLG package, the rest of the dry aircraft, propane and seat ballast. |
| `Performance/State.py`: altitude, speed, density | `state.py` | ISA written out, so `ambiance` is not needed. |
| `Performance/Segments.py`: takeoff, climb, cruise and landing thrust-to-weight constraints | `trim.py` | Runway and climb-gradient constraints do not apply to vertical flight. Power required comes from a trim of lift ducts, wings and pushers, ported from the SkyRacer repo's own scripts. |
| Constraint diagram, T/W against W/S | `constraints.py` | The rule book fixes the lift-disc area, so the diagram is power required against race weight, limited by continuous, burst and one-cylinder-out power. |
| `Performance/Mission.py`: mass chain with fuel fractions and Breguet | `mission.py` | Same mass chain, integrated from power and time: hover, climb, race, one extra lap, hover to land, 6 % held back. |
| `Performance/Stability.py`: tail sizing for static margin | `stability.py` | Tandem-wing neutral point against the CG, and the fan thrust needed to hold pitch. |
| GPkit geometric program | none | Not used. The upstream model does not run as committed (`Segments.py` and `Performance.py` are unfinished), and the SkyRacer's trim is not a posynomial. Plain numpy with bisection. |

The upstream `pyavd/` package is untouched.

## Where the numbers come from

Geometry, weights, fan and aero models and power plant figures are from the SkyRacer repo, branch
`alpha` (Nov 2026): `x1_skyracer_blender.py`, `X1_SkyRacer_FanTilt/FAN_TILT_RESULTS.md`,
`X1_SkyRacer_PowerOpfplg1500/README.md` and the rule book v1.0. `tests/test_x1.py` holds this model to
that repo's published hover, 150 mph and top-speed figures.

Assumptions made here, not taken from the SkyRacer repo:

- Where the OPFPLG package and the propane sit along the body (the rest of the dry mass is placed so
  the race CG matches the repo's).
- The mission profile: 30 s hover, a 500 ft/min vertical climb, 20 s transition at continuous power,
  a constant-pace race, one 1-minute extra lap, 1 minute of hover to land, 6 % of the propane held back.
- Turns are flown as level flight at n times the weight.
- Drag charged to added wing area in the wing-loading trade.
- The 4,192 lb case assumes the 2,800 lb dry weight was built on the earlier 533 kg power plant figure.

Concept and design stage. No SkyRacer has been built or flown; nothing here is test data.
