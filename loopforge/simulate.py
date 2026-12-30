"""State-space simulation with exact zero-order-hold discretisation."""
from dataclasses import dataclass
import numpy as np
from scipy.linalg import expm
from scipy.signal import tf2ss
from .systems import PID, TransferFunction


def realise(num, den):
    if len(den) == 1:  # static gain
        return np.zeros((0, 0)), np.zeros((0, 1)), np.zeros((1, 0)), np.array([[num[0] / den[0]]])
    return tf2ss(num, den)


def open_loop(plant: TransferFunction):
    """Inputs [r, d, n]; outputs [y, u]. The reference drives the plant directly."""
    A, B, C, D = plant.ss()
    Bw = np.hstack([B, B, 0 * B])
    Cz = np.vstack([C, 0 * C])
    Dz = np.array([[D[0, 0], D[0, 0], 0], [1, 0, 0]])
    return A, Bw, Cz, Dz


def closed_loop(plant: TransferFunction, pid: PID):
    """Unity feedback: d adds at the plant input, n adds at the sensor."""
    A, B, C, D = plant.ss()
    Ac, Bc, Cc, Dc = realise(*pid.tf())
    dp, dc = D[0, 0], Dc[0, 0]
    if abs(1 + dp * dc) < 1e-12:
        raise ValueError("algebraic loop: 1 + Dp*Dc = 0")
    k = 1 / (1 + dp * dc)
    n1, n2 = len(A), len(Ac)
    cy = k * np.hstack([C, dp * Cc])
    dy = k * np.array([[dp * dc, dp, -dp * dc]])
    ce = -cy
    de = np.array([[1, 0, -1]]) - dy
    cu = np.hstack([np.zeros((1, n1)), Cc]) + dc * ce
    du = dc * de
    Af = np.zeros((n1 + n2, n1 + n2))
    Af[:n1, :n1], Af[n1:, n1:] = A, Ac
    Af += np.vstack([B @ cu, Bc @ ce])
    Bf = np.vstack([B @ (du + [[0, 1, 0]]), Bc @ de])
    return Af, Bf, np.vstack([cy, cu]), np.vstack([dy, du])


def stability(A) -> str:
    p = np.linalg.eigvals(A)
    tol = 1e-7 * max(1.0, np.abs(p).max(initial=0))
    if np.any(p.real > tol):
        return "unstable"
    axis = p[np.abs(p.real) <= tol]
    if not axis.size:
        return "stable"
    repeated = any(np.sum(np.abs(axis - a) < 1e-4) > 1 for a in axis)
    return "unstable" if repeated else "marginally stable"


def auto_duration(A) -> float:
    re = np.linalg.eigvals(A).real
    if np.any(re > 1e-7):
        return float(np.clip(5 / re.max(), 1, 100))
    decay = -re[re < -1e-7]
    return float(np.clip(8 / decay.min(), 1, 500)) if decay.size else 20.0


@dataclass(frozen=True)
class Scenario:
    duration: float = 0.0  # 0 = automatic
    samples: int = 2000
    dist_kind: str = "none"  # none | step | pulse
    dist_mag: float = 0.5
    dist_time: float = 0.0
    noise_std: float = 0.0
    seed: int = 0


def disturbance(t, sc: Scenario):
    if sc.dist_kind == "none":
        return np.zeros_like(t)
    on = t >= sc.dist_time
    if sc.dist_kind == "pulse":  # width: 1 % of the horizon
        on &= t < sc.dist_time + 0.01 * t[-1]
    return sc.dist_mag * on


def noise(size, std, seed):
    return np.random.default_rng(seed).normal(0, std, size) if std else np.zeros(size)


class Cancelled(Exception):
    pass


def simulate(model, sc: Scenario, t=None, cancel=None):
    """Return dict of t, r, y, u, measured. Inputs are held between samples."""
    A, B, C, D = model
    if t is None:
        t = np.linspace(0, sc.duration or auto_duration(A), sc.samples)
    r, d, n = np.ones_like(t), disturbance(t, sc), noise(t.size, sc.noise_std, sc.seed)
    w = np.column_stack([r, d, n])
    order = len(A)
    M = np.zeros((order + 3, order + 3))
    M[:order, :order], M[:order, order:] = A, B
    Md = expm(M * (t[1] - t[0]))
    Ad, forced = Md[:order, :order], w @ Md[:order, order:].T
    x = np.zeros((t.size, order))
    with np.errstate(over="ignore", invalid="ignore"):
        for k in range(t.size - 1):
            if cancel is not None and not k % 256 and cancel.is_set():
                raise Cancelled
            x[k + 1] = Ad @ x[k] + forced[k]
        z = x @ C.T + w @ D.T
    z[~np.isfinite(z)] = np.nan  # overflow of a diverging response
    return dict(t=t, r=r, y=z[:, 0], u=z[:, 1], measured=z[:, 0] + n)
