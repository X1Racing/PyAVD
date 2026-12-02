"""X1 SkyRacer model checks. Run from the repo root:  python3 -m pytest tests/test_x1.py"""
import dataclasses
import pytest
from x1 import SkyRacer, State
from x1 import trim, mission, stability

ac = SkyRacer()


def test_matches_skyracer_repo():
    # FAN_TILT_RESULTS.md, built configuration, fully loaded 3,500 lb
    assert trim.hover(dataclasses.replace(ac, cant_r=0.0))["P"] == pytest.approx(1066, rel=0.01)
    assert trim.level(ac, 150)["P"] == pytest.approx(1030, rel=0.01)
    assert trim.level(dataclasses.replace(ac, inc_r=5.0), 150)["P"] == pytest.approx(1018, rel=0.01)
    assert trim.vmax(ac, 1500) == pytest.approx(177, abs=2)
    assert trim.vmax(ac, 1913) == pytest.approx(192, abs=2)


def test_rule_geometry_and_mass():
    assert ac.disc_area_ft2 == pytest.approx(42.2, abs=0.1)
    m, y, z = ac.mass_cg()
    assert m == pytest.approx(3500) and y == pytest.approx(0.168, abs=1e-6) and z == pytest.approx(0.661, abs=1e-6)


def test_hover_scales_with_weight_and_density():
    h0 = trim.hover(ac)["P"]
    assert trim.hover(ac, 4000)["P"] == pytest.approx(h0 * (4000 / 3500) ** 1.5, rel=0.01)
    assert trim.hover(ac, rho=State(0, 20).rho)["P"] > h0


def test_mission_mass_chain():
    rows, s = mission.fly(ac, mission.race_profile(130, 30))
    ends = [r["end_lb"] for r in rows]
    assert all(a > b for a, b in zip([ac.race_lb] + ends, ends))          # PyAVD: M[i] <= M[i-1]
    assert sum(r["fuel_lb"] for r in rows) == pytest.approx(ac.race_lb - s["end_lb"], rel=1e-6)
    assert s["ok"]
    assert mission.max_pace(ac, 44) < mission.max_pace(ac, 22)


def test_wings_are_unstable_without_the_fans():
    assert stability.wings(ac)["static_margin"] < 0
