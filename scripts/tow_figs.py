#!/usr/bin/env python3
"""Figures and measured values of one recorded run with the towed dolly, for scripts/build_tow_deck.py.

    python3 scripts/tow_figs.py logs/flow_YYYYmmdd_HHMMSS [--lang en|ja] [--out docs/images/tow_check]
"""
import argparse, json, math, os, sys
import numpy as np
import plot_flow as P
from plot_flow import plt, L, R
from matplotlib.lines import Line2D
from matplotlib.patches import Polygon
sys.path.insert(0, os.path.join(P.ROOT, "ros2_ws", "src", "triorb_sim_bridge", "triorb_sim_bridge"))
import tow_planner as T
sys.path.insert(0, os.path.join(P.ROOT, "isaac"))
import triorb_body as TB

PULL, PUSH, HITCH = "#257de0", "#d9480f", "#087b78"
JA = {"pull": "引く", "push back": "押して後退", "TriOrb": "TriOrb", "dolly + cage": "台車＋カゴ車", "path of the dolly": "台車の経路",
      "time [min]": "時間 [分]", "hitch angle [deg]": "連結部の角度 [°]", "design limit ±25°": "設計の範囲 ±25°",
      "start": "開始位置", "1 cart from the truck": "1 トラックから", "2 empty cart": "2 空のカゴ車"}


def tr(s):
    return JA.get(s, P._(s)) if P.LANG == "ja" else s


def outline(ax, rob, dol, loaded, a=1.0, z=4):
    ax.add_patch(Polygon(P.rect(*dol, *(P.CART if loaded else P.DOLLY)), closed=True, fc="#f6d9a8" if loaded else "#fff0d6", ec="#8a5a00", lw=0.8, alpha=a, zorder=z))
    ax.add_patch(Polygon(TB.outline_at(*rob), closed=True, fc="#7fd8d4", ec="#087b78", lw=0.8, alpha=a, zorder=z + 0.1))


def runs(mask):
    idx = np.where(mask)[0]
    return np.split(idx, np.where(np.diff(idx) > 1)[0] + 1) if idx.size else []


def path_lines(ax, D, sel, lw=2.0):
    for kinds, col in ((("tow",), PULL), (("dock", "place"), PUSH)):
        for run in runs(sel & np.isin(D["step"], kinds)):
            ax.plot(D["dx"][run], D["dy"][run], color=col, lw=lw, solid_capstyle="round", zorder=3.5 if col == PUSH else 3)


def legend(ax, loc="lower right", size=9):
    ax.legend(handles=[Line2D([], [], color=PULL, lw=2.5, label=tr("pull")), Line2D([], [], color=PUSH, lw=2.5, label=tr("push back"))],
              loc=loc, fontsize=size, framealpha=0.95, edgecolor=P.GRID)


def base(x0, x1, y0, y1, w):
    fig, ax = plt.subplots(figsize=(w, w * (y1 - y0) / (x1 - x0)), dpi=200)
    fig.subplots_adjust(0, 0, 1, 1)
    ax.set_xlim(x0, x1); ax.set_ylim(y0, y1); ax.set_aspect("equal"); ax.axis("off")
    return fig, ax


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("log"); ap.add_argument("--lang", default="en"); ap.add_argument("--out", default=os.path.join(P.ROOT, "docs", "images", "tow_check"))
    a = ap.parse_args(); P.set_lang(a.lang)
    out = os.path.join(a.out, a.lang); os.makedirs(out, exist_ok=True)
    D = P.load_rows(os.path.join(a.log, "trajectory.csv")); evs = P.load_events(os.path.join(a.log, "events.csv"))
    carts0 = json.load(open(os.path.join(a.log, "carts_start.json"))); carts1 = json.load(open(os.path.join(a.log, "carts_end.json")))
    plan = json.load(open(os.path.join(P.ROOT, "usd", "plan_colliders.json")))
    ok = ~np.isnan(D["dx"]) & (D["phase"] >= 1)

    # --- values
    M = {"phases": []}
    cur = {k: list(v[:4]) for k, v in carts0.items()}; at, prev = {}, None
    t0 = next(e["t"] for e in evs if e["ev"] == "mission:start"); t1 = next(e["t"] for e in evs if e["ev"] == "mission:end")
    for k in range(1, 6):
        m = ok & (D["phase"] == k); pe = [e for e in evs if e["phase"] == k]
        pick = next(e["d"] for e in pe if e["ev"] == "pick"); drop = next(e["d"] for e in pe if e["ev"] == "drop")
        legs = [e["d"] for e in pe if e["ev"] == "api:run_vel:done"]
        st = D["step"][m]; ds = np.hypot(np.diff(D["dx"][m]), np.diff(D["dy"][m])); push = np.isin(st[1:], ["dock", "place"])
        at[k] = {c: list(v) for c, v in cur.items() if c != str(pick["cart"])}
        obs_all, best = P.Obstacles(plan, at[k]), (9, "")
        obs_out = P.Obstacles(plan, at[k], exclude={prev}) if prev else obs_all
        for i in np.where(m)[0][::3]:
            polys = [TB.outline_at(D["x"][i], D["y"][i], math.radians(D["yaw"][i]), 15), P.rect(D["dx"][i], D["dy"][i], math.radians(D["dyaw"][i]), *(P.CART if D["attached"][i] else P.DOLLY))]
            # the dolly still stands under the cage it has just put down: that one counts only once it is clear of it
            under = prev in at[k] and math.hypot(D["dx"][i] - at[k][prev][0], D["dy"][i] - at[k][prev][1]) < 1.6
            obs = obs_out if under else obs_all
            c = obs.clearance(polys, None); j = int(np.argmin(c))
            if c[j] < best[0]: best = (float(c[j]), obs.names[j])
        tt = D["t"][m]
        M["phases"].append(dict(no=k, cart=pick["cart"], seconds=float(tt[-1] - tt[0]), dist=float(ds.sum()), push=float(ds[push].sum()),
                                hitch=float(np.nanmax(np.abs(D["hang"][m]))), err_mm=drop["error_mm"], spot=drop["spot"], pick=pick["dolly_cart_offset"],
                                path_err_mm=max(l["path_err_mm"] for l in legs), tries=[l["tries"] for l in legs if "tries" in l], gap_mm=1000 * best[0], gap_to=best[1],
                                vmax=float(np.nanmax(D["v"][m]))))
        cur[str(drop["cart"])] = list(drop["cart_pose"]); prev = str(drop["cart"])
    end = next(e["d"] for e in evs if e["ev"] == "mission:end")
    M.update(total_s=float(t1 - t0), dist=sum(p["dist"] for p in M["phases"]), push=sum(p["push"] for p in M["phases"]), other_mm=end["other_cart_max_mm"], n_other=len(carts0) - len({p["cart"] for p in M["phases"]}))
    json.dump(M, open(os.path.join(a.out, "metrics.json"), "w"), indent=1)
    print(json.dumps(M, indent=1))

    # --- whole route
    fig, ax = base(-1.0, 41.5, 11.0, 51.0, 8.4)
    P.draw_plan(ax, plan, {c: v[:4] for c, v in carts0.items()}, labels=True, label_size=9)
    path_lines(ax, D, ok, 1.9); legend(ax, "lower left", 11)
    P.scale_bar(ax, 24.5, 12.0)
    fig.savefig(os.path.join(out, "route.png")); plt.close(fig)

    # --- one picture per transport
    boxes = {1: (0, 12, 33, 47), 2: (0, 12, 33, 47), 3: (0, 41, 33.4, 50.5), 4: (13, 41, 11, 50.5), 5: (0, 41, 11, 50.5)}
    for k, (x0, x1, y0, y1) in boxes.items():
        fig, ax = base(x0, x1, y0, y1, 5.2 if k != 3 else 8.6)
        cp = {c: v[:4] for c, v in at[k].items()}
        P.draw_plan(ax, plan, cp, labels=False)
        m = ok & (D["phase"] == k); path_lines(ax, D, m, 2.6)
        idx = np.where(m)[0]; s = np.concatenate([[0], np.cumsum(np.hypot(np.diff(D["dx"][idx]), np.diff(D["dy"][idx])))])
        pick = next(e for e in evs if e["phase"] == k and e["ev"] == "pick"); drop = next(e for e in evs if e["phase"] == k and e["ev"] == "drop")
        for e, n in ((pick, "A"), (drop, "B")):
            i = int(np.argmin(np.abs(D["t"] - e["t"])))
            outline(ax, (D["x"][i], D["y"][i], math.radians(D["yaw"][i])), (D["dx"][i], D["dy"][i], math.radians(D["dyaw"][i])), True, z=5)
            ax.text(D["dx"][i], D["dy"][i], n, ha="center", va="center", fontsize=11, weight="bold", color="#191919", zorder=8)
        P.scale_bar(ax, x0 + 0.4, y0 + 0.4, 2.0 if k < 3 else 5.0)
        fig.savefig(os.path.join(out, f"transport_{k}.png")); plt.close(fig)

    # --- corner with the train drawn every 0.8 m (first loaded pull: unloading area -> infeed)
    step = next(i for i, st in enumerate(R.STEPS) if st[0] == "tow" and i > 3)
    idx = np.where(ok & (D["step_i"] == step) & (D["step"] == "tow"))[0]
    fig, ax = base(2.6, 9.2, 38.6, 45.8, 5.4)
    P.draw_plan(ax, plan, {}, labels=False)
    ax.plot(D["dx"][idx], D["dy"][idx], color=PULL, lw=2.2, zorder=7); ax.plot(D["x"][idx], D["y"][idx], color="#087b78", lw=1.6, ls=(0, (4, 2)), zorder=7)
    s = np.concatenate([[0], np.cumsum(np.hypot(np.diff(D["dx"][idx]), np.diff(D["dy"][idx])))]); nxt = 4.3
    while nxt < s[-1]:
        i = idx[int(np.searchsorted(s, nxt))]; nxt += 1.5
        outline(ax, (D["x"][i], D["y"][i], math.radians(D["yaw"][i])), (D["dx"][i], D["dy"][i], math.radians(D["dyaw"][i])), True, 0.75)
    P.scale_bar(ax, 2.9, 38.9, 1.0)
    fig.savefig(os.path.join(out, "corner.png")); plt.close(fig)

    # --- hitch angle over the whole run
    fig, ax = plt.subplots(figsize=(6.4, 2.7), dpi=200)
    t = (D["t"][ok] - t0) / 60
    ax.axhspan(-25, 25, color="#eef7f6", zorder=0)
    for y in (-25, 25): ax.axhline(y, color="#a52424", lw=1.2, ls=(0, (5, 3)))
    ax.plot(t, D["hang"][ok], color=HITCH, lw=1.1)
    ax.text(0.1, 26.5, tr("design limit ±25°"), color="#a52424", fontsize=9.5, va="bottom")
    ax.set_ylim(-34, 34); ax.set_xlim(0, t[-1]); ax.set_yticks([-25, -10, 0, 10, 25]); ax.set_xlabel(tr("time [min]"), fontsize=10); ax.set_ylabel(tr("hitch angle [deg]"), fontsize=10)
    ax.tick_params(labelsize=9, colors=P.INK2)
    for q in ("top", "right"): ax.spines[q].set_visible(False)
    ax.grid(axis="y", color=P.GRID, lw=0.6); fig.tight_layout(); fig.savefig(os.path.join(out, "hitch.png")); plt.close(fig)


if __name__ == "__main__":
    main()
