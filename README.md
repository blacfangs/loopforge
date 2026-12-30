# LoopForge

Desktop tool for analysing continuous-time SISO systems and tuning P/PI/PID controllers.

## Features
- Transfer-function or state-space (SISO) models, with conversion between them
- Comparison of the uncontrolled plant, P, PI, manual PID and auto-tuned PID, each with its own gains
- Overlay of other ticked systems using the controller being edited
- Metrics table, pole-zero map, input disturbance, seeded sensor noise
- Ziegler-Nichols auto-tuning; versioned JSON projects; CSV, PNG and SVG export

## Screenshot
![LoopForge, headless capture](docs/screenshot.png)

## Install and run (Linux, Python 3.10+)
    python3 -m venv .venv && . .venv/bin/activate
    pip install -e '.[test]'
    python -m loopforge

Startup examples are bundled in `loopforge/examples.json`. On Debian/Ubuntu, Qt may also
need `sudo apt install libxcb-cursor0 libegl1`.

## Use
1. Pick "Third-order lag", press **Auto-tune**: "PID auto" (Ku = 8) is added to the plot.
2. Tick P, PI, PID; choose "Edit gains of" to adjust each one.
3. Set a step disturbance and compare "disturbance deviation".
4. Save with Ctrl+S (format in [docs/maths.md](docs/maths.md); try `examples/demo_project.json`).

Ctrl+O open, Ctrl+E responses CSV, Ctrl+M metrics CSV, Ctrl+P plot, Ctrl+T theme.

## Tests
    pytest
    python benchmarks/bench.py

## Architecture and stack
`systems` (models), `simulate` (state space), `analysis` (metrics, tuning) and `engine`
(comparison, cache, files) do not import Qt. `gui` is presentation only.
NumPy/SciPy for numerics, PySide6 for the UI, pyqtgraph for plotting.

## PID tuning
The auto-tuner finds the ultimate gain Ku and period Tu from the plant's phase crossover,
then applies the classic Ziegler-Nichols table. Expect large overshoot; treat the gains as a
starting point. It refuses plants that have no ultimate gain. See [docs/maths.md](docs/maths.md).

## Performance
- One matrix exponential per simulation; a 32-entry cache, so editing one controller
  does not recompute the others.
- One worker thread. A new request cancels the running simulation within 256 samples.

Third-order PID loop, median of 7. "Cold" clears the cache; draw is an offscreen
`setData` plus `grab` of one curve; peak is Python-traced memory of one cold run.

Linux-6.18.44-fc-v5796-x86_64-with-glibc2.39, x86_64, 1 CPUs, Python 3.12.3, NumPy 2.6.0, SciPy 1.18.1

| samples | compute ms | cached ms | peak MiB | draw ms |
|---|---|---|---|---|
| 500 | 1.49 | 0.18 | 0.09 | 1.16 |
| 2000 | 4.06 | 0.21 | 0.35 | 1.31 |
| 10000 | 17.49 | 0.19 | 1.76 | 1.79 |
| 20000 | 34.45 | 0.17 | 3.21 | 2.16 |


## Limitations
SISO, continuous time, no delays. Ziegler-Nichols only (no relay tuning); it refuses plants
without an ultimate gain. High-order or converted state-space polynomials can be poorly
conditioned (simulation and poles use the matrices, zeros and tuning use polynomials).
Very long horizons can miss behaviour between samples. Overlay plants are not auto-tuned.
System edits reset the auto-tuned gains.

## Licence and credits
MIT. No third-party code is copied. Depends on NumPy and SciPy (BSD-3), pyqtgraph (MIT) and
PySide6 (LGPL-3.0); python-control (BSD-3) covers similar ground and is not used.
