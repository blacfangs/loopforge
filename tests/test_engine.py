import json, threading
from pathlib import Path
import numpy as np
import pytest
from scipy import signal
from loopforge import analysis as an, engine, simulate as sim
from loopforge.systems import PID, StateSpace, TransferFunction as TF, build_plant, parse_poly

LAG = TF.create([1], [1, 1])
THIRD = TF.create([1], [1, 3, 3, 1])
SECOND = TF.create([1], [1, 3, 2])


def test_parsing():
    for text in ("1 3 2", "1,3,2", "s^2 + 3s + 2"):
        assert np.allclose(parse_poly(text), [1, 3, 2])
    assert np.allclose(parse_poly("2*s**2-1"), [2, 0, -1])
    for bad in ("s^^2", "a b", "", "nan", "2s3"):
        with pytest.raises(ValueError):
            parse_poly(bad)


@pytest.mark.parametrize("num,den", [([1], [0]), ([0], [1, 1]), ([1, 0, 0], [1, 1])])
def test_invalid_systems(num, den):
    with pytest.raises(ValueError):
        TF.create(num, den)


def test_poles_zeros():
    g = TF.create([1, 4], [1, 3, 2])
    assert np.allclose(sorted(g.poles()), [-2, -1])
    assert np.allclose(g.zeros(), [-4])


def test_first_order_step_and_metrics():
    model = sim.open_loop(LAG)
    run = sim.simulate(model, sim.Scenario(duration=10, samples=5001))
    assert np.allclose(run["y"], 1 - np.exp(-run["t"]), atol=1e-10)
    m = an.metrics(run["t"], run["y"], an.final_value(model))
    assert m["rise time"] == pytest.approx(np.log(9), abs=5e-3)
    assert m["settling time"] == pytest.approx(np.log(50), abs=5e-3)
    assert m["overshoot %"] == 0 and m["peak time"] is None


@pytest.mark.parametrize("pid", [PID(2), PID(2, 1), PID(2, 1, 0.5)])
def test_closed_loop_matches_scipy(pid):
    n, d = pid.tf()
    num = np.polymul(n, SECOND.num)
    den = np.polyadd(np.polymul(d, SECOND.den), num)
    run = sim.simulate(sim.closed_loop(SECOND, pid), sim.Scenario(duration=10))
    _, ref = signal.step((num, den), T=run["t"])
    assert np.allclose(run["y"], ref, atol=1e-6)


def test_disturbance():
    sc = sim.Scenario(duration=40, dist_kind="step", dist_mag=2, dist_time=20)
    p_only = sim.simulate(sim.closed_loop(LAG, PID(4)), sc)
    pi = sim.simulate(sim.closed_loop(LAG, PID(4, 4)), sc)
    assert p_only["y"][-1] == pytest.approx(1.2, abs=1e-6)  # (4 + 2) / 5
    assert pi["y"][-1] == pytest.approx(1.0, abs=1e-6)  # integrator rejects d


def test_noise_is_reproducible_and_at_sensor():
    model = sim.closed_loop(LAG, PID(2))
    sc = sim.Scenario(duration=5, noise_std=0.1, seed=3)
    a, b = sim.simulate(model, sc), sim.simulate(model, sc)
    assert np.array_equal(a["y"], b["y"])
    added = sim.noise(sc.samples, 0.1, 3)
    assert np.allclose(a["measured"], a["y"] + added)
    assert np.allclose(a["u"], 2 * (1 - a["measured"]))


def test_unstable_and_marginal():
    model = sim.open_loop(TF.create([1], [1, -1]))
    assert sim.stability(model[0]) == "unstable"
    assert an.final_value(model) is None
    t = np.linspace(0, 1, 10)
    assert all(v is None for v in an.metrics(t, t, None).values())
    assert sim.stability(sim.open_loop(TF.create([1], [1, 0, 1]))[0]) == "marginally stable"
    assert sim.stability(sim.open_loop(TF.create([1], [1, 0, 0]))[0]) == "unstable"


def test_ziegler_nichols():
    ku, tu = an.ultimate_point(THIRD)
    assert ku == pytest.approx(8) and tu == pytest.approx(2 * np.pi / np.sqrt(3))
    for kind in ("P", "PI", "PID"):
        assert sim.stability(sim.closed_loop(THIRD, an.tune(THIRD, kind))[0]) == "stable"
    with pytest.raises(ValueError):
        an.tune(LAG)


def test_state_space_matches_transfer_function():
    ss = StateSpace.create([[0, 1], [-2, -3]], [0, 1], [1, 0], 0)
    assert np.allclose(ss.num, [1]) and np.allclose(ss.den, [1, 3, 2])
    assert np.allclose(sorted(ss.poles().real), [-2, -1])
    sc = sim.Scenario(duration=8)
    a, b = (sim.simulate(sim.closed_loop(g, PID(3, 2, 1)), sc)["y"] for g in (ss, SECOND))
    assert np.allclose(a, b)


@pytest.mark.parametrize("args", [([[1, 2]], [1], [1], 0), ([[1]], [1, 2], [1], 0),
                                  ([[np.nan]], [1], [1], 0), ([[1]], [0], [1], 0)])
def test_bad_state_space(args):
    with pytest.raises(ValueError):
        StateSpace.create(*args)


@pytest.mark.parametrize("pid", [PID(2), PID(2, 1), PID(2, 1, .5)])
def test_against_python_control(pid):
    ct = pytest.importorskip("control")
    loop = ct.feedback(ct.tf(*pid.tf()) * ct.tf(THIRD.num, THIRD.den), 1)
    run = sim.simulate(sim.closed_loop(THIRD, pid), sim.Scenario(duration=15))
    assert np.allclose(run["y"], ct.step_response(loop, run["t"]).outputs, atol=1e-6)


def test_compare_metrics_and_cancel():
    jobs = [("a", LAG, PID(4)), ("b", LAG, PID(4, 4))]
    runs = engine.compare(jobs, sim.Scenario(dist_kind="step", dist_mag=2, dist_time=4))
    assert runs["a"]["metrics"]["steady-state error"] == pytest.approx(0.2)
    assert runs["b"]["metrics"]["steady-state error"] == pytest.approx(0, abs=1e-9)
    assert runs["a"]["metrics"]["disturbance deviation"] == pytest.approx(0.4, abs=1e-4)
    stop = threading.Event()
    stop.set()
    with pytest.raises(sim.Cancelled):
        engine.compare([("c", THIRD, PID(1.234))], sim.Scenario(), stop)


def test_project_roundtrip_exports_and_rejection(tmp_path):
    data = engine.load_project(Path(engine.__file__).parent / "examples.json")
    for s in data["systems"]:
        build_plant(s)
    path = tmp_path / "p.json"
    engine.save_project(path, {k: v for k, v in data.items() if k not in ("format", "version")})
    assert engine.load_project(path) == data
    for bad in ("{", "[]", '{"format": "loopforge", "version": 9}',
                json.dumps({**data, "settings": {"samples": 10**9}})):
        path.write_text(bad)
        with pytest.raises(ValueError):
            engine.load_project(path)
    runs = engine.compare([("P", LAG, PID(1))], sim.Scenario())
    engine.export_responses(tmp_path / "r.csv", runs)
    engine.export_metrics(tmp_path / "m.csv", runs)
    table = np.loadtxt(tmp_path / "r.csv", delimiter=",", skiprows=1)
    assert np.allclose(table[:, 1], runs["P"]["y"])
    assert "final value,0.5" in (tmp_path / "m.csv").read_text()
    with pytest.raises(OSError):
        engine.export_metrics(tmp_path / "no" / "m.csv", runs)
