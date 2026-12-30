# Method and conventions

**Models.** G(s) = N(s)/D(s), proper, normalised so D is monic; converted with
`scipy.signal.tf2ss`.

**Controller.** C(s) = Kp + Ki/s + Kd s/(tau s + 1), tau = Kd/(20 Kp) (0.01 s if Kp = 0).
The filter keeps C proper and limits noise gain. Unused integrators are removed.

**Loop.** e = r - (y + n), plant input u + d. Plant and controller states are joined into
x' = Ax + B[r d n]. Inputs are held over each sample; expm of the augmented matrix gives the
exact discrete update. The pulse disturbance lasts 1 % of the horizon. Noise is white per
sample, so its effective spectrum depends on the sample period.

**Stability.** From eigenvalues of A (relative tolerance 1e-7). Repeated imaginary-axis poles
count as unstable; detecting repeated roots numerically is approximate.

**Metrics** use a run without noise or disturbance. Final value is the DC gain (stable only).
Rise time 10-90 %; settling band 2 %; overshoot relative to final value; error = 1 - final.
Unsettled or undefined quantities show n/a. Peaks are searched within the horizon only.

**Tuning.** Crossovers solve Im[N(jw) conj D(jw)] = 0 with negative real part;
Ku = -1/G(jw), Tu = 2 pi/w. Stability is checked at 0.98 Ku and 1.02 Ku.

| Type | Kp | Ti | Td |
|---|---|---|---|
| P | 0.5 Ku | | |
| PI | 0.45 Ku | Tu/1.2 | |
| PID | 0.6 Ku | Tu/2 | Tu/8 |

Ki = Kp/Ti, Kd = Kp Td.

**State space.** x' = Ax + Bu, y = Cx + Du; G(s) = C(sI - A)^-1 B + D (via `ss2tf`).
Uncontrollable or unobservable modes stay in the simulation and stability test.

**Closed loop.** T(s) = C G / (1 + C G). Disturbance to output: G / (1 + C G).
"Disturbance deviation" is max |y - y_without_disturbance_and_noise| (includes noise).

**Project file** (JSON): `format` "loopforge", `version` 1, `systems` (`name` with `num`,`den`
or `A`,`B`,`C`,`D` strings), `controllers` (`kp`,`ki`,`kd` or null), `settings`, `shown`,
`tuning` (informational record of Ku, Tu). Overlay ticks are not saved.
