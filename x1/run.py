"""Run the whole X1 SkyRacer study:  python3 -m x1.run   (from the repo root; needs numpy + matplotlib).
Writes x1/RESULTS.md, x1/results/results.json and three charts."""
import dataclasses, json, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from . import trim, mission, constraints, stability
from .skyracer import SkyRacer, Powerplant, LB

HERE = os.path.dirname(os.path.abspath(__file__)); OUT = os.path.join(HERE, "results")
C = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17"]; INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"
plt.rcParams.update({"font.size": 10, "axes.edgecolor": GRID, "axes.labelcolor": INK2, "xtick.color": INK2,
                     "ytick.color": INK2, "text.color": INK, "axes.spines.top": False, "axes.spines.right": False,
                     "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8, "lines.linewidth": 2,
                     "legend.frameon": False, "figure.dpi": 130, "axes.titlelocation": "left", "axes.titleweight": "bold"})


def thrust_multiple(ac, p_hp, w):
    lo, hi = 1.0, 3.0
    if trim.hover(ac, w)["P"] > p_hp: return 0.0
    for _ in range(30):
        mid = 0.5 * (lo + hi)
        h = trim.hover(ac, w, n=mid)
        if h["P"] <= p_hp and h["ok"]: lo = mid
        else: hi = mid
    return lo


def at_weight(ac, w):
    return dataclasses.replace(ac, dry_lb=w - ac.fuel_lb - ac.ballast_lb)


def main():
    os.makedirs(OUT, exist_ok=True)
    ac = SkyRacer(); pp = ac.powerplant; R = {}; md = []
    A = md.append
    f0 = lambda x: f"{x:,.0f}"

    # ---- 1. check against the SkyRacer repo -------------------------------------------------
    sq = dataclasses.replace(ac, cant_r=0.0)
    s150 = trim.level(ac, 150); hv = trim.hover(ac)
    chk = [("Hover, fans square (hp)", trim.hover(sq)["P"], 1066),
           ("150 mph, built configuration (hp)", s150["P"], 1030),
           ("Top speed on 1,500 hp (mph)", trim.vmax(ac, 1500), 177),
           ("Top speed on 1,913 hp (mph)", trim.vmax(ac, 1913), 192),
           ("Front / rear duct load at 150 mph, rear incidence 5° (lbf)",
            (lambda s: s["TF"] + s["TR"])(trim.level(dataclasses.replace(ac, inc_r=5.0), 150)), 937 + 1087)]
    R["check"] = [dict(item=a, this=b, repo=c) for a, b, c in chk]

    # ---- 2. mass and CG ---------------------------------------------------------------------
    comps = ac.components(); m, cy, cz = ac.mass_cg(); m1, cy1, _ = ac.mass_cg(fuel_frac=0.06)
    rest = ac.dry_lb - pp.package_kg / LB
    R["mass"] = dict(race_lb=m, cg_y=cy, cg_z=cz, cg_y_end=cy1, rest_lb=rest, package_lb=pp.package_kg / LB,
                     disc_loading=ac.disc_loading(), wing_loading=ac.wing_loading(), wing_ft2=ac.s_ref * 10.7639)

    # ---- 3. constraint diagram --------------------------------------------------------------
    ws = np.linspace(2700, 4700, 21); cv = constraints.curves(ac, ws); lim = constraints.limits(ac)
    R["limits"] = lim
    w_heavy = ac.race_lb + (pp.package_kg - 533.0) / LB          # if nothing else gets lighter
    fig, ax = plt.subplots(figsize=(9.2, 5.6))
    for (k, v), c in zip(cv.items(), C):
        ax.plot(ws, v, color=c, label=k)
    for p, lab in ((pp.cylinders_out_hp(1), "One cylinder out, 1,000 hp"), (pp.p_cont_hp, "Continuous, 1,500 hp"), (pp.p_burst_hp, "Burst with accumulator, 1,913 hp")):
        ax.axhline(p, color=INK2, lw=1.2, ls=(0, (5, 3))); ax.text(2710, p + 14, lab, fontsize=8.5, color=INK2)
    for w, lab in ((ac.race_lb, "Race weight\n3,500 lb"), (w_heavy, f"847 kg package,\nnothing else lighter\n{w_heavy:,.0f} lb")):
        ax.axvline(w, color=INK, lw=1, ls=":"); ax.text(w + 12, 415, lab, fontsize=8.5, color=INK, va="bottom")
    ax.set_xlim(2700, 4700); ax.set_ylim(400, 2400); ax.set_xlabel("Race weight (lb)"); ax.set_ylabel("Shaft power required at the fans (hp)")
    ax.set_title("X1 SkyRacer constraint diagram: power required against race weight")
    top = ax.secondary_xaxis("top", functions=(lambda w: w / ac.disc_area_ft2, lambda d: d * ac.disc_area_ft2)); top.set_xlabel("Disc loading (lb/ft²), four 44 in ducts")
    ax.legend(loc="upper left", bbox_to_anchor=(1.0, 1.0), fontsize=8.5); fig.tight_layout(); fig.savefig(os.path.join(OUT, "constraint_diagram.png")); plt.close(fig)

    # ---- 4. weight ladder -------------------------------------------------------------------
    ladder = []
    for w in (3300, 3500, 3750, 4000, round(w_heavy)):
        a = at_weight(ac, w); h = trim.hover(a); s = trim.level(a, 150)
        ladder.append(dict(w=w, hover=h["P"], tw_cont=thrust_multiple(a, pp.p_cont_hp, w), tw_burst=thrust_multiple(a, pp.p_burst_hp, w),
                           p150=s["P"] if s else None, v_cont=trim.vmax(a, pp.p_cont_hp), v_burst=trim.vmax(a, pp.p_burst_hp),
                           pace44=mission.max_pace(a, 44), pace22=mission.max_pace(a, 22)))
    R["ladder"] = ladder

    # ---- 5. power against speed -------------------------------------------------------------
    sp = np.arange(70, 201, 5); fig, ax = plt.subplots(figsize=(9.2, 5.2))
    for (w, lab), c in zip(((3300, "3,300 lb, propane nearly gone"), (3500, "3,500 lb, race start"), (round(w_heavy), f"{w_heavy:,.0f} lb, 847 kg package")), C):
        a = at_weight(ac, w); p = [(lambda s: s["P"] if s else np.nan)(trim.level(a, v)) for v in sp]
        ax.plot(sp, p, color=c, label=lab); j = int(np.nanargmin(p)); ax.annotate(lab, (sp[j], p[j]), xytext=(0, -13), textcoords="offset points", fontsize=8.5, ha="center")
    ax.plot([150], [1030], "o", ms=7, mfc="white", mec=INK, mew=1.5, label="SkyRacer repo, 150 mph: 1,030 hp", zorder=5)
    for p, lab in ((pp.p_cont_hp, "Continuous, 1,500 hp"), (pp.p_burst_hp, "Burst, 1,913 hp")):
        ax.axhline(p, color=INK2, lw=1.2, ls=(0, (5, 3))); ax.text(71, p + 12, lab, fontsize=8.5, color=INK2)
    ax.set_xlim(70, 200); ax.set_ylim(500, 2100); ax.set_xlabel("Airspeed (mph)"); ax.set_ylabel("Shaft power required at the fans (hp)")
    ax.set_title("Trimmed level-flight power, sea level"); ax.legend(loc="upper left", bbox_to_anchor=(0.02, 0.80), fontsize=8.5)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "power_vs_speed.png")); plt.close(fig)

    # ---- 6. race endurance against pace -----------------------------------------------------
    hi_eta = dataclasses.replace(ac, powerplant=dataclasses.replace(pp, eta_fuel_dc=0.60))
    cases = [("46 % fuel to DC (1,500 hp build cycle model)", ac, 0.0), ("60 % (program target)", hi_eta, 0.0),
             ("46 %, a quarter of each lap in 1.5 g turns", ac, 0.25)]
    paces = np.arange(100, 176, 5); fig, ax = plt.subplots(figsize=(9.2, 5.2)); R["endurance"] = {}
    for (lab, a, tf), c in zip(cases, C):
        pm = mission.PowerMap(a); e = [mission.endurance_min(a, v, tf, 1.5, pmap=pm) for v in paces]
        e = [x if x > 0 else np.nan for x in e]; R["endurance"][lab] = dict(zip(map(int, paces), e))
        ax.plot(paces, e, color=c, label=lab)
        k = int(np.nanargmax(e)); ax.annotate(lab, (paces[k], e[k]), xytext=(0, 5), textcoords="offset points", fontsize=8.5)
    for mm, lab in ((22, "Shortest race, 22 min"), (44, "Longest race, 44 min")):
        ax.axhline(mm, color=INK2, lw=1.2, ls=(0, (5, 3))); ax.text(174.5, mm + 0.7, lab, fontsize=8.5, color=INK2, ha="right")
    ax.set_xlim(100, 175); ax.set_ylim(0, 85); ax.set_xlabel("Constant race pace (mph)"); ax.set_ylabel("Race minutes on 200 lb of propane")
    ax.set_title("How long the propane lasts (hover, climb, one extra lap and 6 % reserve taken out)")
    ax.legend(loc="lower left", fontsize=8.5); fig.tight_layout(); fig.savefig(os.path.join(OUT, "race_endurance.png")); plt.close(fig)

    # ---- 7. missions ------------------------------------------------------------------------
    R["missions"] = {}
    for a, tag in ((ac, "46 %"), (hi_eta, "60 %")):
        for mins in ac.race_min:
            v = mission.max_pace(a, mins); rows, summ = mission.fly(a, mission.race_profile(v, mins))
            R["missions"][f"{mins:.0f} min, {tag}"] = dict(pace=v, rows=rows, summary=summ)
    R["flat_out_min"] = dict(e46=mission.endurance_min(ac, trim.vmax(ac, 1500) - 0.5), e60=mission.endurance_min(hi_eta, trim.vmax(hi_eta, 1500) - 0.5))

    # ---- 8. trades --------------------------------------------------------------------------
    R["wing"] = []
    for k in (0.6, 0.8, 1.0, 1.25, 1.5):
        a = dataclasses.replace(ac, wing_scale=k); s = trim.level(a, 150)
        R["wing"].append(dict(scale=k, ft2=a.s_ref * 10.7639, wl=a.wing_loading(), p150=s["P"], v_cont=trim.vmax(a, 1500), th=float(s["th"])))
    drv = dataclasses.replace(ac, powerplant=dataclasses.replace(pp, eta_drive=0.94, p_cont_hp=1500 * 0.94, p_burst_hp=1913 * 0.94))
    R["drive"] = dict(cont=1500 * 0.94, burst=1913 * 0.94, v_cont=trim.vmax(drv, 1500 * 0.94), v_burst=trim.vmax(drv, 1913 * 0.94),
                      pace44=mission.max_pace(drv, 44), tw_burst=thrust_multiple(drv, 1913 * 0.94, 3500))
    R["engine_out"] = dict(avail=pp.cylinders_out_hp(1), acc_hp=pp.acc_hp, hover_start=hv["P"], hover_end=trim.hover(ac, 3312)["P"],
                           acc_min_start=pp.acc_kwh / max((hv["P"] - pp.cylinders_out_hp(1)) * 0.7457, 1e-9) * 60,
                           acc_only_c=hv["P"] * 0.7457 / pp.acc_kwh)
    R["stability"] = stability.wings(ac, 150); R["hover"] = hv; R["s150"] = {k: float(v) for k, v in s150.items()}
    def max_g(p):
        lo, hi = 1.0, 4.0
        for _ in range(20):
            mid = 0.5 * (lo + hi); t_ = trim.level(ac, 150, n=mid)
            if t_ and t_["P"] <= p: lo = mid
            else: hi = mid
        return lo
    vs = np.arange(80, 131, 1.0); ps = [trim.level(ac, v)["P"] for v in vs]; j = int(np.argmin(ps))
    R["extras"] = dict(g_cont=max_g(pp.p_cont_hp), g_burst=max_g(pp.p_burst_hp), tw2_hp=trim.hover(ac, n=2.0)["P"],
                       v_minp=float(vs[j]), p_min=float(ps[j]), burst_s=pp.acc_kwh * 3600 / ((pp.p_burst_hp - pp.p_cont_hp) * 0.7457))
    R["vclimb_500"] = trim.climb_vertical(ac, 500); R["hot_hover"] = trim.hover(ac, rho=constraints.State(0, 20).rho)["P"]

    json.dump(R, open(os.path.join(OUT, "results.json"), "w"), indent=1, default=float)

    # ---- RESULTS.md -------------------------------------------------------------------------
    A("# X1 SkyRacer through PyAVD: results\n")
    A("Generated by `python3 -m x1.run`. Concept and design stage: every figure is a model estimate at sea level, not test data.\n")
    A("## 1. Check against the SkyRacer repo\n\n| | This model | SkyRacer repo |\n|---|---|---|")
    for a_, b_, c_ in chk: A(f"| {a_} | {f0(b_)} | {f0(c_)} |")
    A("\n## 2. Mass and CG (PyAVD dry mass, total mass and CG sums)\n\n| Item | lb | y aft (m) | z (m) |\n|---|---|---|---|")
    for c_ in comps: A(f"| {c_.name} | {f0(c_.lb)} | {c_.y:+.2f} | {c_.z:.2f} |")
    A(f"| **Race weight** | **{f0(m)}** | **{cy:+.3f}** | **{cz:.3f}** |\n")
    A(f"- The 1,500 hp lightweight OPFPLG package is {f0(pp.package_kg)} kg ({f0(pp.package_kg / LB)} lb). Inside a 2,800 lb dry weight that leaves **{f0(rest)} lb** for the airframe, all 10 fan units, tanks, gear and avionics.")
    A(f"- Disc loading {ac.disc_loading():.0f} lb/ft² on {ac.disc_area_ft2:.1f} ft². Wing area {ac.s_ref * 10.7639:.0f} ft², wing loading {ac.wing_loading():.0f} lb/ft² (the ducts carry most of the weight at every speed).")
    A(f"- Burning the propane moves the CG {abs(cy1 - cy) * 1000:.0f} mm aft. Package and propane positions are estimates.\n")
    A("## 3. Constraint diagram\n\n![Constraint diagram](results/constraint_diagram.png)\n")
    A("Heaviest race weight that still meets each constraint:\n\n| Constraint | One cylinder out (1,000 hp) | Continuous (1,500 hp) | Burst (1,913 hp) |\n|---|---|---|---|")
    g = lambda x: "not met" if x <= 0 else ("over 7,000 lb" if x >= 7000 else f"{f0(x)} lb")
    for k, v in lim.items(): A(f"| {k} | {g(v['one cylinder out'])} | {g(v['continuous'])} | {g(v['burst'])} |")
    A("\n## 4. What weight costs\n\n| Race weight (lb) | Hover (hp) | Thrust / weight on continuous | on burst | 150 mph (hp) | Top speed, continuous / burst (mph) | Fastest pace, 22 / 44 min race (mph) |\n|---|---|---|---|---|---|---|")
    pc = lambda v: f0(v) if v > 0 else "cannot finish"
    for r in ladder:
        A(f"| {f0(r['w'])} | {f0(r['hover'])} | {r['tw_cont']:.2f} | {r['tw_burst']:.2f} | {f0(r['p150']) if r['p150'] else 'n/a'} | {f0(r['v_cont'])} / {f0(r['v_burst'])} | {pc(r['pace22'])} / {pc(r['pace44'])} |")
    A(f"\nThe last row is the race weight if the {f0(pp.package_kg)} kg package replaces the earlier 533 kg power plant figure and nothing else gets lighter. Whether the 2,800 lb dry figure already carries the heavier package needs checking against the flight-sim kit's mass items.\n")
    x = R["extras"]
    A(f"- Rule 3.8 encourages thrust over 2 × weight. At 3,500 lb that takes about {f0(x['tw2_hp'])} hp, and the 1,000 lbf per fan limit stops at {hv['thrust_margin']:.2f} because the rear ducts carry {hv['TR'] / (hv['TF'] + hv['TR']) * 100:.0f} % of the weight. Burst power gives {ladder[1]['tw_burst']:.2f}.")
    A(f"- Sustained turn at 150 mph and 3,500 lb: {x['g_cont']:.2f} g on continuous power, {x['g_burst']:.2f} g on burst. A full burst from continuous empties the accumulator in about {x['burst_s']:.0f} s.")
    A(f"- Least power in level flight is {f0(x['p_min'])} hp at about {x['v_minp']:.0f} mph, against {f0(hv['P'])} hp to hover.\n")
    A("![Power against speed](results/power_vs_speed.png)\n")
    A("## 5. Race mission\n\n![Race endurance](results/race_endurance.png)\n")
    A(f"Flat out on continuous power the propane lasts {R['flat_out_min']['e46']:.0f} race minutes at 46 % and {R['flat_out_min']['e60']:.0f} at 60 %.\n")
    for k, v in R["missions"].items():
        A(f"**{k}: fastest constant pace {v['pace']:.0f} mph**, {v['summary']['fuel_left_lb']:.0f} lb of propane left (reserve {v['summary']['reserve_lb']:.0f} lb)\n\n| Segment | Minutes | Mean hp | Propane (lb) | Weight at end (lb) |\n|---|---|---|---|---|")
        for r in v["rows"]: A(f"| {r['segment']} | {r['minutes']:.1f} | {f0(r['mean_hp'])} | {r['fuel_lb']:.1f} | {f0(r['end_lb'])} |")
        A("")
    e = R["engine_out"]
    A("## 6. One cylinder out, and the accumulator\n")
    A(f"- Two of three cylinders give {f0(e['avail'])} hp. Hover needs {f0(e['hover_start'])} hp at 3,500 lb and {f0(e['hover_end'])} hp with the propane nearly gone.")
    A(f"- At race start the accumulator has to add {f0(e['hover_start'] - e['avail'])} hp, which a {pp.acc_kwh} kWh pack can do for about {e['acc_min_start']:.0f} minutes.")
    A(f"- Hover on the accumulator alone would be a {e['acc_only_c']:.0f}C discharge against the pack's {pp.acc_c:.0f}C ({f0(e['acc_hp'])} hp), so rule 3.8's power-off landing is not met by the pack on its own.")
    A(f"- A 500 ft/min vertical climb takes {f0(R['vclimb_500'])} hp; hover on a 35 °C day takes {f0(R['hot_hover'])} hp.\n")
    A("## 7. Wing loading trade (PyAVD's W/S choice)\n\n| Wing chord | Wing area (ft²) | Wing loading (lb/ft²) | 150 mph (hp) | Top speed on 1,500 hp (mph) | Body pitch at 150 mph |\n|---|---|---|---|---|---|")
    for r in R["wing"]: A(f"| × {r['scale']:.2f} | {r['ft2']:.0f} | {r['wl']:.0f} | {f0(r['p150'])} | {f0(r['v_cont'])} | {r['th']:+.1f}° |")
    A("\nAdded area is charged 0.006 m² of drag area per m² of wing (an assumption); fold and hauler fit are not checked here.\n")
    s = R["stability"]
    A("## 8. Pitch stability of the wings\n")
    A(f"- The wings' neutral point is {s['x_np_ahead_of_cg_m']:.2f} m ahead of the CG: static margin {s['static_margin'] * 100:.0f} % of mean chord. The bare airframe is unstable in pitch and relies on the fans and the SI Boost layer.")
    A(f"- At {s['v_mph']:.0f} mph each degree of pitch disturbance takes about {s['duct_lbf_per_deg']:.0f} lbf moved between the front and rear ducts to hold.\n")
    d = R["drive"]
    A("## 9. Drive losses\n")
    A(f"The SkyRacer repo compares fan shaft power straight with the generator's 1,500 hp. With 94 % from the DC link to the fan shafts, {f0(d['cont'])} / {f0(d['burst'])} hp reaches the fans: top speed {f0(d['v_cont'])} / {f0(d['v_burst'])} mph, fastest 44-minute pace {f0(d['pace44'])} mph, thrust / weight on burst {d['tw_burst']:.2f}.\n")
    open(os.path.join(HERE, "RESULTS.md"), "w").write("\n".join(md) + "\n")
    print("\n".join(md))


if __name__ == "__main__":
    main()
