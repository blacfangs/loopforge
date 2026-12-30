"""Transfer functions, controllers and input parsing."""
import re
from dataclasses import dataclass
import numpy as np
from scipy.signal import ss2tf, tf2ss


def parse_poly(text: str) -> np.ndarray:
    """Accept '1 3 2', '1, 3, 2' or 's^2 + 3s + 2'. Highest power first."""
    t = text.strip().lower().replace("**", "^").replace("*", "")
    if "s" not in t:
        c = np.array([float(x) for x in re.split(r"[,\s]+", t) if x])
    else:
        t = t.replace(" ", "")
        num = r"(?:\d+\.?\d*|\.\d+)(?:e[+-]?\d+)?"
        term = re.compile(rf"([+-]?)({num})?(s(?:\^(\d+))?)?")
        powers, pos = {}, 0
        while pos < len(t):
            m = term.match(t, pos)
            sign, coef, s, exp = m.groups()
            if not (coef or s) or (pos and not sign):
                raise ValueError(f"cannot parse polynomial: {text!r}")
            p = int(exp or 1) if s else 0
            if p > 20:
                raise ValueError("order above 20 is not supported")
            powers[p] = powers.get(p, 0.0) + float(coef or 1) * (-1 if sign == "-" else 1)
            pos = m.end()
        c = np.array([powers.get(p, 0.0) for p in range(max(powers), -1, -1)])
    if c.size == 0 or not np.all(np.isfinite(c)):
        raise ValueError("coefficients must be finite numbers")
    return np.trim_zeros(c, "f")


@dataclass(frozen=True)
class TransferFunction:
    num: tuple
    den: tuple

    @classmethod
    def create(cls, num, den):
        n = np.trim_zeros(np.asarray(num, float), "f")
        d = np.trim_zeros(np.asarray(den, float), "f")
        if d.size == 0:
            raise ValueError("denominator is zero")
        if n.size == 0:
            raise ValueError("numerator is zero")
        if not (np.isfinite(n).all() and np.isfinite(d).all()):
            raise ValueError("coefficients must be finite")
        if d.size < 2:
            raise ValueError("denominator must be at least first order")
        if n.size > d.size:
            raise ValueError("improper system: numerator order exceeds denominator order")
        return cls(tuple(n / d[0]), tuple(d / d[0]))

    def ss(self):
        return tf2ss(self.num, self.den)

    def poles(self):
        return np.roots(self.den)

    def zeros(self):
        return np.roots(self.num)

    def __str__(self):
        return f"({fmt(self.num)}) / ({fmt(self.den)})"


@dataclass(frozen=True)
class StateSpace:
    """SISO state-space model. num/den are derived for display and tuning."""
    a: tuple
    b: tuple
    c: tuple
    d: float
    num: tuple
    den: tuple

    @classmethod
    def create(cls, A, B, C, D):
        A = np.atleast_2d(np.asarray(A, float))
        B, C, D = (np.asarray(m, float).ravel() for m in (B, C, D))
        n = len(A)
        if A.shape != (n, n) or not 1 <= n <= 20 or B.size != n or C.size != n or D.size != 1:
            raise ValueError("need A n-by-n (n <= 20), B n-by-1, C 1-by-n, D 1-by-1")
        if not all(np.isfinite(m).all() for m in (A, B, C, D)):
            raise ValueError("matrices must be finite")
        num, den = ss2tf(A, B[:, None], C[None], D[None])
        num = num[0].copy()
        num[np.abs(num) <= 1e-12 * max(1, np.abs(den).max())] = 0
        num = np.trim_zeros(num, "f")
        if not num.size:
            raise ValueError("transfer function is zero")
        return cls(tuple(map(tuple, A)), tuple(B), tuple(C), float(D[0]), tuple(num), tuple(den))

    def ss(self):
        return (np.array(self.a), np.array(self.b)[:, None], np.array(self.c)[None],
                np.array([[self.d]]))

    def poles(self):
        return np.linalg.eigvals(np.array(self.a))

    def zeros(self):
        return np.roots(self.num)

    def __str__(self):
        return f"({fmt(self.num)}) / ({fmt(self.den)})"


def parse_matrix(text: str):
    """Rows separated by ';', entries by spaces or commas."""
    rows = [[float(x) for x in re.split(r"[,\s]+", r.strip()) if x] for r in text.split(";")]
    if len({len(r) for r in rows}) != 1:
        raise ValueError("matrix rows differ in length")
    return np.array(rows)


def build_plant(spec: dict):
    if "A" in spec:
        return StateSpace.create(*(parse_matrix(spec[k]) for k in "ABCD"))
    return TransferFunction.create(parse_poly(spec["num"]), parse_poly(spec["den"]))


def fmt(c) -> str:
    out, order = [], len(c) - 1
    for i, v in enumerate(c):
        p = order - i
        if v:
            var = "" if p == 0 else "s" if p == 1 else f"s^{p}"
            mag = "" if abs(v) == 1 and p else f"{abs(v):.4g}"
            out.append(("- " if v < 0 else "+ ") + mag + var)
    return " ".join(out).removeprefix("+ ") or "0"


@dataclass(frozen=True)
class PID:
    kp: float = 1.0
    ki: float = 0.0
    kd: float = 0.0

    def tf(self):
        """(num, den) with first-order filtered derivative, N = 20."""
        tau = self.kd / (20 * self.kp) if self.kp > 0 and self.kd else (0.01 if self.kd else 0.0)
        kp, ki, kd = self.kp, self.ki, self.kd
        if kd:
            num, den = [kp * tau + kd, kp + ki * tau, ki], [tau, 1.0, 0.0]
        else:
            num, den = [kp, ki], [1.0, 0.0]
        if not ki:  # cancel the unused integrator exactly
            num, den = num[:-1], den[:-1]
        return np.atleast_1d(num).astype(float), np.atleast_1d(den).astype(float)
