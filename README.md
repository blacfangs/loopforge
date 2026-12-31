<picture>
  <source media="(max-width: 600px)" srcset="assets/readme/hero-narrow.svg">
  <img src="assets/readme/hero-wide.svg" width="100%" alt="LoopForge: desktop analysis and PID tuning. Computed step responses of a third-order lag, uncontrolled and with P, PI and PID.">
</picture>

<div align="center">

# LoopForge

**Model a plant, close the loop, and compare what each controller does to it.**

<a href="CHANGELOG.md"><img src="https://img.shields.io/badge/version-0.2.0-5CE1E6?style=flat-square" alt="version: 0.2.0"></a>
<img src="https://img.shields.io/badge/python-3.10%2B-3776AB?style=flat-square&logo=python&logoColor=white" alt="python: 3.10+">
<img src="https://img.shields.io/badge/UI-PySide6-41CD52?style=flat-square&logo=qt&logoColor=white" alt="UI: PySide6">
<img src="https://img.shields.io/badge/numerics-NumPy%20and%20SciPy-013243?style=flat-square&logo=numpy&logoColor=white" alt="numerics: NumPy and SciPy">
<a href="LICENSE"><img src="https://img.shields.io/badge/licence-MIT-8A93A8?style=flat-square" alt="licence: MIT"></a>

[Features](#features) · [A worked example](#a-worked-example) · [Quick start](#quick-start) · [How it works](#how-it-works) · [Performance](#performance)

</div>

<p align="center"><img src="docs/screenshot.png" width="100%" alt="LoopForge application window, headless capture"></p>
<p align="center"><sub>LoopForge, headless capture.</sub></p>

## Features

<table>
<tr>
<td width="50%" valign="top">

### Model
Continuous-time SISO systems as transfer functions or state space, with conversion between them.

</td>
<td width="50%" valign="top">

### Compare
Uncontrolled plant, P, PI, manual PID and auto-tuned PID, each with its own gains. Overlay other ticked systems.

</td>
</tr>
<tr>
<td valign="top">

### Stress
Input disturbance and seeded sensor noise, alongside a metrics table and pole-zero map.

</td>
<td valign="top">

### Keep
Ziegler-Nichols auto-tuning, versioned JSON projects, and CSV, PNG and SVG export.

</td>
</tr>
</table>

## A worked example

The third-order lag, G(s) = 1/(s+1)³, has an ultimate gain Ku = 8. These values come from the LoopForge engine (20 s horizon, 2000 samples, unit step):

| Controller | Kp | Ki | Kd | Rise (s) | Overshoot | Settling, 2 % (s) | Steady-state error |
|:--|--:|--:|--:|--:|--:|--:|--:|
| Uncontrolled | | | | 4.21 | 0 % | 7.52 | 0 |
| P | 4.00 | | | 0.97 | 54.3 % | 18.70 | 0.20 |
| PI | 3.60 | 1.19 | | 1.05 | 56.1 % | not within 20 s | 0 |
| **PID** | 4.80 | 2.65 | 2.18 | 0.85 | 41.6 % | 9.28 | 0 |

Ziegler-Nichols buys speed at the price of large overshoot. Treat the gains as a starting point.

## Quick start

Linux, Python 3.10 or later:

```sh
git clone https://github.com/blacfangs/loopforge.git
cd loopforge
python3 -m venv .venv && . .venv/bin/activate
pip install -e '.[test]'
python -m loopforge
```

On Debian or Ubuntu, Qt may also need `sudo apt install libxcb-cursor0 libegl1`.

**First run**

1. Pick **Third-order lag** and press **Auto-tune**. "PID auto" is added to the plot.
2. Tick P, PI and PID, then use **Edit gains of** to adjust each one.
3. Set a step disturbance and compare *disturbance deviation*.
4. Save with <kbd>Ctrl</kbd>+<kbd>S</kbd>, or open [examples/demo_project.json](examples/demo_project.json).

| Shortcut | Action | Shortcut | Action |
|:--|:--|:--|:--|
| <kbd>Ctrl</kbd>+<kbd>O</kbd> | Open | <kbd>Ctrl</kbd>+<kbd>M</kbd> | Metrics CSV |
| <kbd>Ctrl</kbd>+<kbd>S</kbd> | Save | <kbd>Ctrl</kbd>+<kbd>P</kbd> | Export plot |
| <kbd>Ctrl</kbd>+<kbd>E</kbd> | Responses CSV | <kbd>Ctrl</kbd>+<kbd>T</kbd> | Theme |

Startup examples are bundled in `loopforge/examples.json`.

## How it works

```mermaid
flowchart LR
    G["gui<br/>presentation only"] --> E["engine<br/>comparison, cache, files"]
    E --> S["simulate<br/>state space"]
    E --> A["analysis<br/>metrics, tuning"]
    S --> M["systems<br/>models"]
    A --> M
```

Only `gui` imports Qt, so the numerics can be tested on their own.

The controller uses a filtered derivative, with τ = K<sub>d</sub>/(20K<sub>p</sub>) (0.01 s if K<sub>p</sub> = 0):

$$C(s) = K_p + \frac{K_i}{s} + \frac{K_d\,s}{\tau s + 1}$$

The auto-tuner finds the ultimate gain K<sub>u</sub> and period T<sub>u</sub> at the plant's phase crossover, then applies the classic table. It refuses plants that have no ultimate gain.

| Type | K<sub>p</sub> | T<sub>i</sub> | T<sub>d</sub> |
|:--|:--|:--|:--|
| P | 0.5 K<sub>u</sub> | | |
| PI | 0.45 K<sub>u</sub> | T<sub>u</sub>/1.2 | |
| PID | 0.6 K<sub>u</sub> | T<sub>u</sub>/2 | T<sub>u</sub>/8 |

Method and conventions: [docs/maths.md](docs/maths.md).

## Performance

- One matrix exponential per simulation, and a 32-entry cache, so editing one controller does not recompute the others.
- One worker thread. A new request cancels the running simulation within 256 samples.

<details>
<summary><b>Benchmark: third-order PID loop, median of 7</b></summary>

"Cold" clears the cache; draw is an offscreen `setData` plus `grab` of one curve; peak is Python-traced memory of one cold run.

Environment: Linux-6.18.44-fc-v5796-x86_64-with-glibc2.39, x86_64, 1 CPU, Python 3.12.3, NumPy 2.6.0, SciPy 1.18.1

| Samples | Compute (ms) | Cached (ms) | Peak (MiB) | Draw (ms) |
|--:|--:|--:|--:|--:|
| 500 | 1.49 | 0.18 | 0.09 | 1.16 |
| 2000 | 4.06 | 0.21 | 0.35 | 1.31 |
| 10000 | 17.49 | 0.19 | 1.76 | 1.79 |
| 20000 | 34.45 | 0.17 | 3.21 | 2.16 |

</details>

## Tests and contributing

```sh
pytest
python benchmarks/bench.py
```

See [CONTRIBUTING.md](CONTRIBUTING.md) and the [CHANGELOG](CHANGELOG.md).

## Limitations

- SISO and continuous time only, with no delays.
- Ziegler-Nichols only (no relay tuning).
- High-order or converted state-space polynomials can be poorly conditioned: simulation and poles use the matrices, zeros and tuning use polynomials.
- Very long horizons can miss behaviour between samples.
- Overlay plants are not auto-tuned, and system edits reset the auto-tuned gains.

## Licence and credits

[MIT](LICENSE). No third-party code is copied. Depends on NumPy and SciPy (BSD-3), pyqtgraph (MIT) and PySide6 (LGPL-3.0). python-control (BSD-3) covers similar ground and is a test-only dependency.
