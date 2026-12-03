#!/usr/bin/env python3
"""Float32 covariance forms for the LI/RI IEKF: Joseph vs QR square-root.

Reuses scripts/iekf_convention_mc.py unchanged (same truth, sensors, initial
errors, paired seeds). Adds a square-root covariance filter (P = S S^T, S kept in
float32, time and measurement updates by QR, Kailath/Verhaegen form). It has the
same conditioning benefit as a UD factorisation (condition number sqrt'd), without
the bookkeeping, so it answers "does RI survive float32 with a factored covariance".
"""
import importlib.util, sys, multiprocessing as mp, os, time
from dataclasses import replace
import numpy as np

spec = importlib.util.spec_from_file_location("mc", os.path.join(os.path.dirname(os.path.abspath(__file__)), "iekf_convention_mc.py"))
mc = importlib.util.module_from_spec(spec); sys.modules["mc"] = mc; spec.loader.exec_module(mc)

NX = mc.NX
BaseEKF = mc.InvariantEKF


class SqrtEKF(BaseEKF):
    @property
    def P(self):
        S64 = self.S.astype(np.float64)
        return S64 @ S64.T

    @P.setter
    def P(self, P0):
        P64 = np.asarray(P0, dtype=np.float64)
        w, V = np.linalg.eigh(0.5 * (P64 + P64.T))      # robust when P0 spans > 1e14 (RI far from origin)
        self.S = (V * np.sqrt(np.maximum(w, 0.0))).astype(self.cdt)

    def propagate(self, gyro, accel, dt):
        c = self.cdt
        w = gyro - self.bg; a = accel - self.ba
        R, v, p = self.R, self.v, self.p
        g = mc.gravity(p)
        F0, Gc0 = mc.error_jacobians(self.conv, R, v, p, w, a)
        a_w = R @ a + g
        self.p = p + v * dt + 0.5 * a_w * dt * dt
        self.v = v + a_w * dt
        self.R = R @ mc.so3_exp(w * dt)
        F1, Gc1 = mc.error_jacobians(self.conv, self.R, self.v, self.p, w, a)
        F, Gc = 0.5 * (F0 + F1), 0.5 * (Gc0 + Gc1)
        Fd = F * dt
        Phi = (np.eye(NX) + Fd + 0.5 * Fd @ Fd).astype(c)
        Qc_half = np.sqrt(np.diag(self.Qc) * dt)
        Qd_c = (Gc * Qc_half[None, :]).astype(c)
        A = np.hstack([Phi @ self.S, Qd_c])                  # NX x (NX+13)
        _, Rr = np.linalg.qr(A.T.astype(c))                   # A^T = Q R  ->  A A^T = R^T R
        self.S = Rr[:NX, :NX].T.astype(c)

    def _update(self, z, H, Rn):
        c = self.cdt
        H = H.astype(c); m = H.shape[0]
        Rc = np.linalg.cholesky(Rn.astype(np.float64)).astype(c)
        B = np.zeros((m + NX, m + NX), dtype=c)
        B[:m, :m] = Rc; B[:m, m:] = H @ self.S; B[m:, m:] = self.S
        _, Rr = np.linalg.qr(B.T)
        L = Rr.T                                              # lower-triangular post-array
        Re, G, Sn = L[:m, :m], L[m:, :m], L[m:, m:]
        K = np.linalg.solve(Re.T, G.T).T                      # K = G Re^{-1}
        self.S = Sn.astype(c)
        d = (K @ z.astype(c)).astype(np.float64)
        dR, dv, dp = mc.se23_exp(d[0:9])
        if self.conv == "RI":
            self.R, self.v, self.p = dR @ self.R, dR @ self.v + dv, dR @ self.p + dp
        else:
            self.R, self.v, self.p = self.R @ dR, self.R @ dv + self.v, self.R @ dp + self.p
        self.bg = self.bg + d[mc.BG]; self.ba = self.ba + d[mc.BA]; self.bp = self.bp + d[mc.BP]


def worker(arg):
    form, sc, seed = arg
    mc.InvariantEKF = SqrtEKF if form == "sqrt" else BaseEKF
    r = mc.run_pair((sc, seed))
    return form, sc.name, seed, r


def metrics(runs):
    out = {}
    for conv in ("LI", "RI"):
        n = len(runs); fail = 0; yaw = []; tilt = []; anees = []
        for r in runs:
            x = r[conv]
            bad = bool(np.any(x["bad"]))
            fail += bad
            if bad: continue
            h = len(x["t"]) // 2
            yaw.append(np.sqrt(np.mean(x["yaw"][h:] ** 2))); tilt.append(np.sqrt(np.mean(x["tilt"][h:] ** 2)))
            anees.append(np.mean(x["nees"][h:]))
        out[conv] = dict(fail=f"{fail}/{n}", yaw=np.mean(yaw) if yaw else np.nan,
                         tilt=np.mean(tilt) if tilt else np.nan, anees=np.mean(anees) if anees else np.nan)
    return out


if __name__ == "__main__":
    runs = int(sys.argv[1]); names = sys.argv[2:]
    scs = {}
    for n in names:
        base = n.replace("_f32", "")
        scs[n] = mc.SCENARIOS[n] if n in mc.SCENARIOS else replace(mc.SCENARIOS[base], name=n, cov_dtype="float32")
    jobs = [(f, scs[n], s) for n in names for f in ("joseph", "sqrt") for s in range(1, runs + 1)]
    t0 = time.time()
    with mp.Pool(max(1, (os.cpu_count() or 2))) as pool:
        res = pool.map(worker, jobs, chunksize=1)
    print(f"# {runs} seeds, float32 covariance, {time.time()-t0:.0f} s")
    print(f"{'scenario':<20}{'form':<8}{'conv':<5}{'fail':<7}{'yaw RMS°':>9}{'tilt RMS°':>10}{'ANEES':>8}")
    for n in names:
        for f in ("joseph", "sqrt"):
            rr = [r for (ff, nn, s, r) in res if ff == f and nn == n]
            m = metrics(rr)
            for conv in ("LI", "RI"):
                x = m[conv]
                print(f"{n:<20}{f:<8}{conv:<5}{x['fail']:<7}{x['yaw']:>9.2f}{x['tilt']:>10.3f}{x['anees']:>8.2f}")
