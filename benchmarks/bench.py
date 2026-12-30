"""python benchmarks/bench.py : engine and drawing costs, measured separately."""
import os, platform, time, tracemalloc
from statistics import median
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import numpy, scipy, pyqtgraph
from loopforge import engine, simulate as sim
from loopforge.systems import PID, TransferFunction

app = pyqtgraph.mkQApp()
plot = pyqtgraph.PlotWidget()
plot.resize(900, 500)
curve = plot.plot()
plot.show()
jobs = [("PID", TransferFunction.create([1], [1, 3, 3, 1]), PID(4, 2, 2))]


def timed(fn):
    out = []
    for _ in range(7):
        engine.CACHE.clear() if fn.__name__ == "cold" else None
        start = time.perf_counter()
        fn()
        out.append(1000 * (time.perf_counter() - start))
    return median(out)


print(f"{platform.platform()}, {platform.processor()}, {os.cpu_count()} CPUs, Python "
      f"{platform.python_version()}, NumPy {numpy.__version__}, SciPy {scipy.__version__}\n")
print("| samples | compute ms | cached ms | peak MiB | draw ms |\n|---|---|---|---|---|")
for n in (500, 2000, 10000, 20000):
    sc = sim.Scenario(samples=n)

    def cold():
        return engine.compare(jobs, sc)

    def cached():
        engine.compare(jobs, sc)

    def draw():
        curve.setData(run["t"], run["y"])
        plot.grab()

    compute = timed(cold)
    engine.CACHE.clear()
    tracemalloc.start()
    run = cold()["PID"]
    peak = tracemalloc.get_traced_memory()[1] / 2**20
    tracemalloc.stop()
    print(f"| {n} | {compute:.2f} | {timed(cached):.2f} | {peak:.2f} | {timed(draw):.2f} |")
