"""Comparison runs, caching and project/CSV files. No Qt."""
import csv, json
from collections import OrderedDict
from dataclasses import asdict
import numpy as np
from . import analysis as an, simulate as sim
from .systems import PID, build_plant

NAMES = ("Uncontrolled", "P", "PI", "PID", "PID auto")
CACHE = OrderedDict()  # used only by the single worker thread


def run_one(plant, pid, sc, T, cancel=None):
    key = (plant, pid, sc, T)
    if key in CACHE:
        CACHE.move_to_end(key)
        return CACHE[key]
    model = sim.open_loop(plant) if pid is None else sim.closed_loop(plant, pid)
    t = np.linspace(0, T, sc.samples)
    run = sim.simulate(model, sc, t, cancel)
    clean = run
    if sc.noise_std or sc.dist_kind != "none":
        clean = sim.simulate(model, sim.Scenario(samples=sc.samples), t, cancel)
    m = an.metrics(t, clean["y"], an.final_value(model))
    dev = np.abs(run["y"] - clean["y"]).max()
    m["disturbance deviation"] = float(dev) if sc.dist_kind != "none" else None
    run.update(metrics=m, state=sim.stability(model[0]), poles=np.linalg.eigvals(model[0]),
               zeros=plant.zeros() if pid is None else np.roots(np.polymul(pid.tf()[0], plant.num)))
    CACHE[key] = run
    while len(CACHE) > 32:
        CACHE.popitem(last=False)
    return run


def horizon(jobs, sc):
    """One shared time span: longest non-diverging run, else the shortest diverging one."""
    if sc.duration:
        return sc.duration
    good, bad = [], []
    for _, plant, pid in jobs:
        A = (sim.open_loop(plant) if pid is None else sim.closed_loop(plant, pid))[0]
        (bad if sim.stability(A) == "unstable" else good).append(sim.auto_duration(A))
    T = max(good) if good else min(bad)
    return max(T, 2 * sc.dist_time) if sc.dist_kind != "none" else T


def compare(jobs, sc, cancel=None):
    """jobs: [(label, plant, PID or None)] -> {label: run}."""
    if not jobs:
        raise ValueError("nothing selected to compare")
    T = horizon(jobs, sc)
    return {label: run_one(plant, pid, sc, T, cancel) for label, plant, pid in jobs}


def save_project(path, data):
    with open(path, "w", encoding="utf-8") as f:
        json.dump({"format": "loopforge", "version": 1, **data}, f, indent=2, allow_nan=False)


def load_project(path):
    """Parse and fully validate; raises ValueError or OSError."""
    with open(path, encoding="utf-8") as f:
        text = f.read(1_000_001)
    if len(text) > 1_000_000:
        raise ValueError("project file is too large")
    try:
        d = json.loads(text)
        if d["format"] != "loopforge" or d["version"] != 1:
            raise ValueError("unsupported project format or version")
        if not d["systems"]:
            raise ValueError("no systems")
        for s in d["systems"]:
            str(s["name"])
            build_plant(s)
        for name, g in d["controllers"].items():
            if name not in NAMES[1:]:
                raise ValueError(f"unknown controller {name}")
            if g is not None and not all(0 <= v <= 1e6 for v in asdict(PID(**g)).values()):
                raise ValueError("gain out of range")
        sc = sim.Scenario(**d["settings"])
        if not (200 <= sc.samples <= 20000 and sc.dist_kind in ("none", "step", "pulse")
                and 0 <= sc.duration <= 1e6 and 0 <= sc.noise_std <= 1e6
                and abs(sc.dist_mag) <= 1e6 and 0 <= sc.dist_time <= 1e6
                and isinstance(sc.seed, int) and 0 <= sc.seed <= 999999):
            raise ValueError("setting out of range")
        if not set(d["shown"]) <= set(NAMES):
            raise ValueError("unknown curve name")
    except (KeyError, TypeError, AttributeError, RecursionError) as exc:
        raise ValueError(f"malformed project: {exc!r}") from exc
    return d


def export_responses(path, runs):
    cols, head = [next(iter(runs.values()))["t"]], ["t"]
    for label, r in runs.items():
        for key in ("y", "u", "measured"):
            head.append(f"{label} {key}")
            cols.append(r[key])
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(head)
        w.writerows(zip(*cols))


def export_metrics(path, runs):
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["metric", *runs])
        for name in next(iter(runs.values()))["metrics"]:
            w.writerow([name, *(r["metrics"][name] for r in runs.values())])
