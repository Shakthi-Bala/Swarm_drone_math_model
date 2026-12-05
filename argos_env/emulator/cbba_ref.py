"""Reference implementation of the Phase 5 CBBA protocol (same logic as buzz/phase5_cbba.bzz).

Agents sit on the launch pad (formation 0) and exchange CBBA tables over the radio graph
(range comm_range, one step delay, one message per agent per step carrying one chunk of the
task table plus that chunk's timestamp vector). Used by emu_phase5.py and for quick tests.
"""
import numpy as np

NONE = -1


def win(ya, za, yb, zb):
    """Strict total order on (bid, owner): higher bid wins, equal bids go to the lower id."""
    return ya > yb or (ya == yb and za < zb)


class Agent:
    def __init__(self, i, forms, N, chunk, R):
        self.i, self.N, self.R, self.C = i, N, R, chunk
        self.forms = forms                      # list of (S x 3) arrays; index 0 = pad
        self.F = len(forms) - 1                 # formations 1..F are tasks
        self.S = len(forms[1])
        self.T = self.F * self.S
        self.nch = (self.T + chunk - 1) // chunk
        self.y = np.zeros(self.T)          # integer bids (mm)
        self.z = np.full(self.T, NONE, dtype=int)
        self.s = np.zeros((self.nch, N), dtype=int)
        self.bundle = []                        # task indices in order added
        self.pf = [-1] * (self.F + 1)           # slot per formation
        self.start = forms[0][i].copy()
        self.changed_tick = 0

    # ---- helpers
    def task(self, f, s): return (f - 1) * self.S + s
    def fs(self, g): return g // self.S + 1, g % self.S

    # ---- conflict resolution (Choi, Brunet, How 2009, Table 1) for one task
    def _rule(self, j, zk, yk, k, sk_row, si_row, c):
        i = self.i
        zi, yi = self.z[j], self.y[j]
        upd = rst = False
        def newer(m): return sk_row[m] > si_row[m]
        if zk == k:
            if zi == i:
                if win(yk, k, yi, i): upd = True
            elif zi == k: upd = True
            elif zi != NONE:
                if newer(zi) or win(yk, k, yi, zi): upd = True
            else: upd = True
        elif zk == i:
            if zi == k: rst = True
            elif zi not in (i, NONE):
                if newer(zi): rst = True
        elif zk != NONE:                         # sender thinks a third agent m owns it
            m = zk
            if zi == i:
                if newer(m) and win(yk, m, yi, i): upd = True
            elif zi == k:
                if newer(m): upd = True
                else: rst = True
            elif zi == m:
                if newer(m): upd = True
            elif zi != NONE:
                n = zi
                if newer(m) and newer(n): upd = True
                elif newer(m) and win(yk, m, yi, n): upd = True
                elif newer(n) and si_row[m] > sk_row[m]: rst = True
            else:
                if newer(m): upd = True
        else:                                    # sender thinks unassigned
            if zi == k: upd = True
            elif zi not in (i, NONE):
                if newer(zi): upd = True
        if upd:
            self.z[j], self.y[j] = zk, yk
        elif rst:
            self.z[j], self.y[j] = NONE, 0.0

    def receive(self, msg, tick):
        k, c, ys, zs, sk = msg
        lo = c * self.C
        si = self.s[c]
        for off in range(len(ys)):
            self._rule(lo + off, int(zs[off]), float(ys[off]), k, sk, si, c)
        # timestamps: direct contact with k, indirect info about everyone else
        for m in range(self.N):
            if m != self.i and m != k and sk[m] > self.s[c][m]:
                self.s[c][m] = sk[m]
        self.s[c][k] = tick

    # ---- bundle management
    def release(self):
        for n, g in enumerate(self.bundle):
            if self.z[g] != self.i:
                for g2 in self.bundle[n:]:
                    if self.z[g2] == self.i:
                        self.z[g2], self.y[g2] = NONE, 0.0
                    f, _ = self.fs(g2); self.pf[f] = -1
                self.bundle = self.bundle[:n]
                return True
        return False

    def build(self):
        """Ordered bundle: the next task is always in formation len(bundle)+1, so the marginal
        score of a task depends only on the previous item (diminishing-marginal-gain safe)."""
        added = False
        while len(self.bundle) < self.F:
            f = len(self.bundle) + 1
            prev = self.start if f == 1 else self.forms[f - 1][self.pf[f - 1]]
            cost = np.linalg.norm(self.forms[f] - prev, axis=1)
            bid = np.floor((self.R - cost) * 1000 + 0.5)   # integer millimetres of score
            best = None
            for s in range(self.S):
                g = self.task(f, s)
                yj, zj = self.y[g], self.z[g]
                ok = zj == NONE or win(bid[s], self.i, yj, zj)
                if ok and (best is None or bid[s] > best[0]): best = (bid[s], s, g)
            if best is None: break
            b, s, g = best
            self.y[g], self.z[g] = b, self.i
            self.bundle.append(g); self.pf[f] = s; added = True
        return added

    def step_planning(self, tick):
        a = self.release()
        b = self.build()
        self.s[:, self.i] = tick
        return a or b

    def message(self, tick):
        c = (tick + self.i) % self.nch
        lo, hi = c * self.C, min((c + 1) * self.C, self.T)
        return (self.i, c, self.y[lo:hi].copy(), self.z[lo:hi].copy(), self.s[c].copy())


def plan(forms, comm_range=5.0, chunk=25, R=100.0, max_ticks=1500, quiet=3 * 16 * 4, verbose=False):
    """Run the planning phase on the pad. Returns (agents, ticks_to_converge or None)."""
    N = len(forms[0]); pad = forms[0]
    D = np.linalg.norm(pad[:, None] - pad[None], axis=2)
    nbrs = [[j for j in range(N) if j != i and D[i, j] <= comm_range] for i in range(N)]
    ag = [Agent(i, forms, N, chunk, R) for i in range(N)]
    inbox = [[] for _ in range(N)]
    last_change = 0
    for t in range(1, max_ticks + 1):
        for i in range(N):
            for m in inbox[i]: ag[i].receive(m, t)
        inbox = [[] for _ in range(N)]
        changed = False
        before = [(a.y.copy(), a.z.copy()) for a in ag] if False else None
        for a in ag:
            zy = (a.z.tobytes(), a.y.tobytes())
            a.step_planning(t)
            if (a.z.tobytes(), a.y.tobytes()) != zy: changed = True
        for a in ag:
            m = a.message(t)
            for j in nbrs[a.i]: inbox[j].append(m)
        # global convergence check: every agent holds identical tables and a full valid bundle
        if t % 8 == 0:
            z0, y0 = ag[0].z, ag[0].y
            same = all((a.z == z0).all() and np.allclose(a.y, y0) for a in ag)
            full = all(len(a.bundle) == a.F for a in ag)
            if verbose and t % 80 == 0:
                print(t, "same", same, "full", full, "claimed", int((z0 >= 0).sum()))
            if same and full:
                return ag, t
    return ag, None


def check(ag):
    """Validate the plan: one agent per task and one task per formation per agent."""
    F, S = ag[0].F, ag[0].S
    owner = {}
    for a in ag:
        for f in range(1, F + 1):
            s = a.pf[f]
            if s < 0: return False, f"agent {a.i} has no slot in formation {f}"
            if (f, s) in owner: return False, f"slot ({f},{s}) claimed by {owner[(f, s)]} and {a.i}"
            owner[(f, s)] = a.i
    return True, "ok"


def plan_cost(ag):
    tot = 0.0
    for a in ag:
        p = a.start
        for f in range(1, a.F + 1):
            q = a.forms[f][a.pf[f]]; tot += np.linalg.norm(q - p); p = q
    return tot


def optimal_cost(forms):
    from scipy.optimize import linear_sum_assignment
    tot = 0.0
    for f in range(1, len(forms)):
        C = np.linalg.norm(forms[f - 1][:, None] - forms[f][None], axis=2)
        r, c = linear_sum_assignment(C); tot += C[r, c].sum()
    return tot


def preassigned_cost(forms):
    return sum(np.linalg.norm(forms[f][i] - forms[f - 1][i]) for f in range(1, len(forms)) for i in range(len(forms[0])))


def plan_settle(forms, comm_range=5.0, chunk=25, R=100.0, ticks=800):
    """Run a fixed number of ticks; report the last tick at which any bundle changed."""
    N = len(forms[0]); pad = forms[0]
    D = np.linalg.norm(pad[:, None] - pad[None], axis=2)
    nbrs = [[j for j in range(N) if j != i and D[i, j] <= comm_range] for i in range(N)]
    ag = [Agent(i, forms, N, chunk, R) for i in range(N)]
    inbox = [[] for _ in range(N)]
    last = 0; valid_since = None
    for t in range(1, ticks + 1):
        for i in range(N):
            for m in inbox[i]: ag[i].receive(m, t)
        inbox = [[] for _ in range(N)]
        for a in ag:
            b = list(a.bundle); a.step_planning(t)
            if a.bundle != b: last = t
        for a in ag:
            m = a.message(t)
            for j in nbrs[a.i]: inbox[j].append(m)
        if t % 4 == 0:
            ok, _ = check(ag)
            valid_since = (valid_since if (ok and valid_since is not None) else (t if ok else None))
    return ag, last, valid_since
