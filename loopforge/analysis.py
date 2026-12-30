"""Step metrics and Ziegler-Nichols ultimate-gain tuning."""
import numpy as np
from .simulate import closed_loop, stability
from .systems import PID, TransferFunction


def final_value(model):
    """DC gain from r to y, or None if there is no finite final value."""
    A, B, C, D = model
    if stability(A) != "stable":
        return None
    return float(D[0, 0] - (C[0] @ np.linalg.solve(A, B[:, 0]) if len(A) else 0))


def metrics(t, y, final):
    """10-90 % rise, 2 % settling, error = 1 - final. None means undefined."""
    out = dict.fromkeys(["rise time", "peak time", "overshoot %", "settling time",
                         "steady-state error", "peak", "final value"])
    if final is None:
        return out
    out.update({"final value": final, "steady-state error": 1 - final})
    if abs(final) < 1e-9:
        return out
    z = y / final
    i = int(np.argmax(z))
    out.update({"peak": float(y[i]), "overshoot %": float(max(0, z[i] - 1) * 100)})
    if z[i] > 1.0005:
        out["peak time"] = float(t[i])
    lo, hi = np.flatnonzero(z >= 0.1), np.flatnonzero(z >= 0.9)
    if lo.size and hi.size:
        out["rise time"] = float(t[hi[0]] - t[lo[0]])
    outside = np.flatnonzero(np.abs(z - 1) > 0.02)
    if not outside.size:
        out["settling time"] = 0.0
    elif outside[-1] < t.size - 1:
        out["settling time"] = float(t[outside[-1] + 1])
    return out


def ultimate_point(plant: TransferFunction):
    """Smallest proportional gain giving sustained oscillation, and its period."""
    def on_axis(c):  # coefficients in w of c(jw)
        return np.asarray(c) * 1j ** np.arange(len(c) - 1, -1, -1)

    d = on_axis(plant.den)
    p = np.polymul(on_axis(plant.num), d.conj())
    found = []
    for w in np.roots(p.imag):
        if abs(w.imag) < 1e-7 and w.real > 1e-7:
            w = w.real
            re = np.polyval(p, w).real
            if re < 0:
                found.append((abs(np.polyval(d, w)) ** 2 / -re, 2 * np.pi / w))
    for ku, tu in sorted(found):
        below = stability(closed_loop(plant, PID(0.98 * ku))[0])
        above = stability(closed_loop(plant, PID(1.02 * ku))[0])
        if below == "stable" and above == "unstable":
            return float(ku), float(tu)
    raise ValueError("no ultimate gain: Ziegler-Nichols does not apply to this plant "
                     "(e.g. first or second order without delay or right-half-plane zero)")


def tune(plant, kind: str = "PID") -> PID:
    """Ziegler-Nichols gains, refused if they do not stabilise the loop."""
    gains = _table(plant, kind)
    if stability(closed_loop(plant, gains)[0]) != "stable":
        raise ValueError(f"Ziegler-Nichols {kind} gains do not stabilise this plant")
    return gains


def _table(plant, kind):
    ku, tu = ultimate_point(plant)
    if kind == "P":
        return PID(0.5 * ku)
    if kind == "PI":
        return PID(0.45 * ku, 0.45 * ku / (tu / 1.2))
    return PID(0.6 * ku, 0.6 * ku / (tu / 2), 0.6 * ku * tu / 8)
