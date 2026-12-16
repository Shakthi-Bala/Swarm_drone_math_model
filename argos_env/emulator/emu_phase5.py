#!/usr/bin/env python3
"""Python stand-in for the ARGoS environment, for Phase 5 (CBBA bundle assignment).

NOT the real simulator. Planning runs the exact CBBA protocol of buzz/phases/phase5_cbba.bzz
(emulator/cbba_ref.py) over the pad's radio graph; flight re-implements the environment's
dynamics (10 ticks/s, speed cap, acceleration limit, hard walls, collision counting).
Output goes to results/<name>/ with the same files as tools/run.py (+ plan.csv).

  python3 emulator/emu_phase5.py --name emu_p5_cbba
"""
import argparse, csv, json, os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); ENV = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import cbba_ref as cb


def load_formations(path):
    data, names = {}, {}
    with open(path) as fh:
        for r in csv.DictReader(fh):
            f = int(r["formation"]); names[f] = r["name"]
            data.setdefault(f, {})[int(r["slot"])] = (float(r["x"]), float(r["y"]), float(r["z"]))
    return [np.array([data[f][i] for i in sorted(data[f])]) for f in sorted(data)]


def run(a):
    forms = load_formations(a.formations)
    N = len(forms[0]); dt = 1.0 / a.tps
    ticks = int(round(a.duration * a.tps)); plan_ticks = int(round(a.plan_time * a.tps))
    F = len(forms) - 1
    pos = forms[0].copy(); vel = np.zeros((N, 3)); prev = pos.copy()
    lo = np.array([-a.room[0] / 2, -a.room[1] / 2, 0.0]); hi = np.array([a.room[0] / 2, a.room[1] / 2, a.room[2]])

    # ---- planning phase on the pad (CBBA over the radio graph)
    D0 = np.linalg.norm(pos[:, None] - pos[None], axis=2)
    nbrs = [[j for j in range(N) if j != i and D0[i, j] <= a.comm_range] for i in range(N)]
    ag = [cb.Agent(i, forms, N, a.chunk, a.reward) for i in range(N)]
    inbox = [[] for _ in range(N)]
    last_change = 0
    for t in range(1, plan_ticks + 1):
        for i in range(N):
            for m in inbox[i]: ag[i].receive(m, t)
        inbox = [[] for _ in range(N)]
        for x in ag:
            before = list(x.bundle); x.step_planning(t)
            if x.bundle != before: last_change = t
        for x in ag:
            m = x.message(t)
            for j in nbrs[x.i]: inbox[j].append(m)
    valid, why = cb.check(ag)
    plan_cost = cb.plan_cost(ag) if valid else float("nan")
    pf = [list(x.pf) for x in ag]                      # pf[i][f] = slot of drone i in formation f

    # ---- flight
    metrics, collisions, traj = [], [], []
    contact = np.zeros((N, N), bool); wall_contact = np.zeros(N, bool)
    drone_ev = wall_ev = 0; min_sep = np.inf; min_tick = 0; min_pair = (0, 0); path = np.zeros(N)
    fallback = 0
    for k in range(ticks):
        t = k * dt
        cmd = np.zeros((N, 3))
        if t >= a.plan_time:
            ts = t - a.plan_time
            f = min(int(np.floor(ts / a.segment)) + 1, F)
            for i in range(N):
                s = pf[i][f]
                if s < 0:
                    s = int(np.argmin(np.linalg.norm(forms[f] - pos[i], axis=1))); pf[i][f] = s; fallback += 1
                v = forms[f][s] - pos[i]; n = np.linalg.norm(v)
                if n > a.max_speed: v *= a.max_speed / n
                cmd[i] = v
        dv = cmd - vel; nn = np.linalg.norm(dv, axis=1, keepdims=True)
        dv = np.where(nn > a.max_accel * dt, dv * (a.max_accel * dt) / np.maximum(nn, 1e-12), dv)
        vel = vel + dv; prev = pos.copy(); new = pos + vel * dt
        for ax in range(3):
            u, o = new[:, ax] < lo[ax], new[:, ax] > hi[ax]
            new[u, ax] = lo[ax]; new[o, ax] = hi[ax]; vel[u | o, ax] = 0.0
        pos = new; path += np.linalg.norm(pos - prev, axis=1)
        D = np.linalg.norm(pos[:, None] - pos[None], axis=2)
        iu = np.triu_indices(N, 1); dd = D[iu]; step_min = dd.min()
        if step_min < min_sep:
            m = int(dd.argmin()); min_sep = step_min; min_tick = k + 1; min_pair = (int(iu[0][m]), int(iu[1][m]))
        close = np.zeros((N, N), bool); close[iu] = dd < a.collision_distance
        for (x, y) in zip(*np.nonzero(close & ~contact)):
            drone_ev += 1; collisions.append((k + 1, (k + 1) * dt, "drone", int(x), int(y), float(D[x, y])))
        contact = close
        wd = np.minimum.reduce([a.room[0] / 2 - np.abs(pos[:, 0]), a.room[1] / 2 - np.abs(pos[:, 1]), a.room[2] - pos[:, 2]])
        wc = wd < a.radius
        for x in np.nonzero(wc & ~wall_contact)[0]:
            wall_ev += 1; collisions.append((k + 1, (k + 1) * dt, "wall", int(x), -1, float(wd[x])))
        wall_contact = wc
        metrics.append((k + 1, (k + 1) * dt, step_min, int(close.sum()), drone_ev, wall_ev))
        if (k + 1) % a.log_every == 0:
            for i in range(N): traj.append((k + 1, (k + 1) * dt, i, *pos[i], *vel[i]))

    out = os.path.join(a.out_root, a.name); os.makedirs(out, exist_ok=True)
    def w(fn, header, rows):
        with open(os.path.join(out, fn), "w", newline="") as fh:
            cw = csv.writer(fh); cw.writerow(header); cw.writerows(rows)
    w("metrics.csv", "tick,time,min_separation,pairs_in_contact,drone_collisions,wall_collisions".split(","), metrics)
    w("collisions.csv", "tick,time,type,a,b,distance".split(","), collisions)
    w("trajectory.csv", "tick,time,id,x,y,z,vx,vy,vz".split(","), traj)
    w("plan.csv", ["drone"] + [f"formation_{f}" for f in range(1, F + 1)], [[i] + pf[i][1:] for i in range(N)])
    with open(a.formations) as src, open(os.path.join(out, "formations.csv"), "w") as dst: dst.write(src.read())
    summary = dict(num_drones=N, ticks=ticks, time=ticks * dt, collision_distance=a.collision_distance,
                   max_accel=a.max_accel, drone_collisions=drone_ev, wall_collisions=wall_ev,
                   min_separation=float(min_sep), min_separation_tick=min_tick, min_separation_pair=list(min_pair),
                   path_length_total=float(path.sum()), path_length_mean=float(path.mean()),
                   path_length_max=float(path.max()), path_length=[float(x) for x in path],
                   emulated=True, plan_time=a.plan_time, plan_valid=bool(valid), plan_note=why,
                   plan_last_bundle_change_s=last_change * dt, plan_cost_m=plan_cost, fallback_picks=fallback,
                   comm_range=a.comm_range, chunk=a.chunk)
    json.dump(summary, open(os.path.join(out, "summary.json"), "w"), indent=2)
    return out, summary


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", required=True)
    ap.add_argument("--formations", default=os.path.join(ENV, "formations", "show50.csv"))
    ap.add_argument("--out-root", default=os.path.join(ENV, "results"))
    ap.add_argument("--plan-time", type=float, default=45.0)
    ap.add_argument("--duration", type=float, default=None, help="default: plan-time + 230")
    ap.add_argument("--segment", type=float, default=25.0)
    ap.add_argument("--chunk", type=int, default=25)
    ap.add_argument("--reward", type=float, default=100.0)
    ap.add_argument("--tps", type=int, default=10)
    ap.add_argument("--max-speed", dest="max_speed", type=float, default=1.0)
    ap.add_argument("--max-accel", dest="max_accel", type=float, default=2.0)
    ap.add_argument("--radius", type=float, default=0.35)
    ap.add_argument("--collision-distance", dest="collision_distance", type=float, default=0.7)
    ap.add_argument("--comm-range", dest="comm_range", type=float, default=5.0)
    ap.add_argument("--room", type=lambda s: [float(x) for x in s.split(",")], default=[20, 20, 8])
    ap.add_argument("--log-every", dest="log_every", type=int, default=5)
    args = ap.parse_args()
    if args.duration is None: args.duration = args.plan_time + 230.0
    o, s = run(args)
    print(f"wrote {o}: plan valid={s['plan_valid']} ({s['plan_note']}), last bundle change {s['plan_last_bundle_change_s']:.1f}s, "
          f"plan {s['plan_cost_m']:.1f} m, flown {s['path_length_total']:.1f} m, drone collisions {s['drone_collisions']}")
