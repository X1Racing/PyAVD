"""Static pitch stability of the wings (PyAVD: Models/Performance/Stability.py).

PyAVD places a tailplane for a positive static margin. The SkyRacer is a tandem wing with the CG
behind the mid-point, flown by its fans, so this reports where the wings' neutral point sits and how
much fan thrust it takes to hold a pitch disturbance.
"""
import math
from .skyracer import LBF, MPH
from .state import RHO0


def wings(ac, v_mph=150.0, rho=RHO0):
    xf = -((ac.duct_yf - ac.chord_f / 4) - ac.cg_y)                 # quarter-chord ahead of CG (+)
    xr = -((ac.duct_yr - ac.chord_r / 4) - ac.cg_y)
    k = 1 - ac.downwash * 2 * ac.cla / (math.pi * ac.ar_f)          # rear wing sees less angle change
    sf, sr = ac.s_f, ac.s_r * k
    x_np = (xf * sf + xr * sr) / (sf + sr)                          # ahead of CG (+) = unstable
    mac = (ac.s_f * ac.chord_f + ac.s_r * ac.chord_r) * ac.wing_scale / ac.s_ref
    q = 0.5 * rho * (v_mph / MPH) ** 2
    m_alpha = q * ac.cla * (xf * sf + xr * sr)                      # N m per rad, + = nose-up with nose-up
    arm = ac.duct_yr - ac.duct_yf
    return dict(x_np_ahead_of_cg_m=x_np, static_margin=-x_np / mac, mac_m=mac,
                m_alpha_nm_per_deg=math.radians(1) * m_alpha,
                duct_lbf_per_deg=math.radians(1) * m_alpha / arm / LBF, v_mph=v_mph)
