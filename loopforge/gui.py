import json, sys, threading
from dataclasses import asdict
from pathlib import Path
import pyqtgraph as pg
from PySide6 import QtCore, QtGui, QtSvg, QtWidgets as W
from . import analysis as an, engine, simulate as sim
from .systems import PID, build_plant

HERE = Path(__file__).parent
COLORS = dict(zip(engine.NAMES, ("#f4a22a", "#c060c0", "#3cb371", "#2a9df4", "#e5484d")))
FIELDS = ("num", "den", "A", "B", "C", "D")


class Signals(QtCore.QObject):
    done = QtCore.Signal(int, object)


class Job(QtCore.QRunnable):
    def __init__(self, ident, jobs, sc, cancel, signals):
        super().__init__()
        self.args = ident, jobs, sc, cancel, signals

    def run(self):
        ident, jobs, sc, cancel, signals = self.args
        try:
            result = engine.compare(jobs, sc, cancel)
        except sim.Cancelled:
            return
        except Exception as exc:  # shown to the user
            result = exc
        signals.done.emit(ident, result)


def spin(value, hi=1e6, step=0.1, lo=0.0):
    s = W.QDoubleSpinBox(minimum=lo, maximum=hi, decimals=4, singleStep=step)
    s.setValue(value)
    return s


class Main(W.QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("LoopForge")
        self.setWindowIcon(QtGui.QIcon(str(HERE / "icon.svg")))
        self.resize(1280, 800)
        self.systems, self.runs, self.tuning, self.curves = [], {}, None, {}
        self.gains = {"P": PID(2), "PI": PID(2, 1), "PID": PID(3, 2, 1), "PID auto": None}
        self.generation, self.cancel = 0, threading.Event()
        self.pool = QtCore.QThreadPool(maxThreadCount=1)
        self.signals = Signals()
        self.signals.done.connect(self.finished)
        self.timer = QtCore.QTimer(singleShot=True, interval=80)
        self.timer.timeout.connect(self.start)

        side = W.QWidget()
        form = W.QFormLayout(side)
        self.list = W.QListWidget(toolTip="Tick other systems to overlay them")
        form.addRow(self.list)
        for label, fn in (("Add / duplicate", self.duplicate), ("Delete", self.delete)):
            form.addRow(self.button(label, fn))
        self.model = W.QComboBox()
        self.model.addItems(["Transfer function", "State space"])
        self.model.activated.connect(self.model_changed)
        form.addRow("Model", self.model)
        self.fields = {k: W.QLineEdit(toolTip="Polynomial or coefficients" if len(k) > 1 else
                                      "Matrix: rows separated by ';'") for k in FIELDS}
        self.form = form
        for k, e in self.fields.items():
            e.editingFinished.connect(self.edited)
            form.addRow(k, e)
        self.checks = {n: W.QCheckBox(n, checked=n in ("Uncontrolled", "PID")) for n in engine.NAMES}
        for c in self.checks.values():
            c.toggled.connect(self.request)
            form.addRow(c)
        self.edit = W.QComboBox()
        self.edit.addItems(engine.NAMES[1:])
        self.edit.setCurrentText("PID")
        self.edit.currentTextChanged.connect(self.show_gains)
        form.addRow("Edit gains of", self.edit)
        self.spins = [spin(0), spin(0), spin(0)]
        for label, s in zip(("Kp", "Ki (1/s)", "Kd (s)"), self.spins):
            s.valueChanged.connect(self.gain_changed)
            form.addRow(label, s)
        form.addRow(self.button("Auto-tune (Ziegler-Nichols)", self.autotune))
        self.duration = spin(0, step=1)
        self.duration.setToolTip("Seconds; 0 = automatic")
        self.samples = W.QSpinBox(minimum=200, maximum=20000, value=2000, singleStep=500)
        self.dist = W.QComboBox()
        self.dist.addItems(["none", "step", "pulse"])
        self.dmag, self.dtime = spin(0.5, lo=-1e6), spin(5, step=1)
        self.dmag.setToolTip("Added at the plant input")
        self.noise = spin(0, step=0.01)
        self.noise.setToolTip("Gaussian sensor noise standard deviation")
        self.seed = W.QSpinBox(maximum=999999)
        self.settings = dict(duration=self.duration, samples=self.samples, dist_kind=self.dist,
                             dist_mag=self.dmag, dist_time=self.dtime, noise_std=self.noise,
                             seed=self.seed)
        for label, wid in self.settings.items():
            form.addRow(label.replace("_", " "), wid)
            (wid.currentTextChanged if wid is self.dist else wid.valueChanged).connect(self.request)
        self.signals_box = W.QCheckBox("Show u and measurement")
        self.signals_box.toggled.connect(self.draw)
        form.addRow(self.signals_box)

        self.step = pg.PlotWidget(title="Unit reference step")
        self.step.addLegend()
        self.step.setLabels(bottom="Time (s)", left="Amplitude")
        self.pz = pg.PlotWidget(title="Poles (x) and zeros (o)")
        self.pz.setLabels(bottom="Real", left="Imaginary")
        for p in (self.step, self.pz):
            p.showGrid(x=True, y=True, alpha=0.3)
        self.table = W.QTableWidget()
        self.info = W.QPlainTextEdit(readOnly=True)
        lower = W.QSplitter()
        for wid in (self.pz, self.table, self.info):
            lower.addWidget(wid)
        right = W.QSplitter(QtCore.Qt.Vertical)
        right.addWidget(self.step)
        right.addWidget(lower)
        right.setSizes([480, 300])
        scroll = W.QScrollArea(widgetResizable=True)
        scroll.setWidget(side)
        split = W.QSplitter()
        split.addWidget(scroll)
        split.addWidget(right)
        split.setSizes([320, 960])
        self.setCentralWidget(split)

        menu = self.menuBar().addMenu("&File")
        for label, key, fn in (("Open project", "Ctrl+O", self.open_project),
                               ("Save project", "Ctrl+S", self.save_project),
                               ("Export responses CSV", "Ctrl+E", lambda: self.export("csv")),
                               ("Export metrics CSV", "Ctrl+M", lambda: self.export("metrics")),
                               ("Export plot", "Ctrl+P", lambda: self.export("plot")),
                               ("Toggle theme", "Ctrl+T", self.theme),
                               ("Quit", "Ctrl+Q", self.close)):
            menu.addAction(label, fn).setShortcut(QtGui.QKeySequence(key))
        self.dark = False
        self.theme()
        self.list.currentRowChanged.connect(self.select)
        self.list.itemChanged.connect(self.request)
        self.apply(engine.load_project(HERE / "examples.json"))

    def button(self, label, fn):
        b = W.QPushButton(label)
        b.clicked.connect(fn)
        return b

    def error(self, title, exc):
        W.QMessageBox.warning(self, title, str(exc))

    # systems
    def refresh_list(self, row):
        self.list.blockSignals(True)
        self.list.clear()
        for s in self.systems:
            item = W.QListWidgetItem(s["name"], self.list)
            item.setCheckState(QtCore.Qt.Unchecked)
        self.list.blockSignals(False)
        self.list.setCurrentRow(row)
        self.select(row)

    def select(self, row):
        if row < 0:
            return
        s = self.systems[row]
        ss = "A" in s
        self.model.setCurrentIndex(int(ss))
        for k, e in self.fields.items():
            e.setText(s.get(k, ""))
            self.form.setRowVisible(e, (len(k) == 1) == ss)
        self.request()

    def model_changed(self, index):
        s = self.systems[self.list.currentRow()]
        if index == ("A" in s):
            return
        try:
            p = build_plant(s)
        except ValueError as exc:
            self.error("Convert model", exc)
            self.model.setCurrentIndex(int("A" in s))
            return
        text = lambda m: "; ".join(" ".join(f"{v:.17g}" for v in r) for r in m)
        new = (dict(zip("ABCD", map(text, p.ss()))) if index else
               {"num": " ".join(f"{v:.17g}" for v in p.num),
                "den": " ".join(f"{v:.17g}" for v in p.den)})
        self.systems[self.list.currentRow()] = {"name": s["name"], **new}
        self.select(self.list.currentRow())

    def edited(self):
        s = self.systems[self.list.currentRow()]
        new = {k: self.fields[k].text() for k in FIELDS if k in s}
        if any(s[k] != v for k, v in new.items()):
            s.update(new)
            self.tuning = self.gains["PID auto"] = None  # tuned for the old plant
            self.show_gains()
            self.request()

    def duplicate(self):
        s = dict(self.systems[self.list.currentRow()])
        s["name"] += " (copy)"
        self.systems.append(s)
        self.refresh_list(len(self.systems) - 1)

    def delete(self):
        if len(self.systems) > 1:
            row = self.list.currentRow()
            del self.systems[row]
            self.refresh_list(min(row, len(self.systems) - 1))

    # controllers
    def show_gains(self, *_):
        name = self.edit.currentText()
        g = self.gains[name] or PID(0)
        for i, (s, v) in enumerate(zip(self.spins, (g.kp, g.ki, g.kd))):
            s.blockSignals(True)
            s.setValue(v)
            s.blockSignals(False)
            s.setEnabled(self.gains[name] is not None and (name != "P" or i == 0)
                         and (name != "PI" or i < 2))

    def gain_changed(self, *_):
        self.gains[self.edit.currentText()] = PID(*(s.value() for s in self.spins))
        self.request()

    def autotune(self):
        try:
            plant = build_plant(self.systems[self.list.currentRow()])
            self.gains["PID auto"] = an.tune(plant)
            ku, tu = an.ultimate_point(plant)
        except Exception as exc:
            self.error("Auto-tune", exc)
            return
        self.tuning = {"method": "ziegler-nichols", "ku": ku, "tu": tu}
        self.edit.setCurrentText("PID auto")
        self.show_gains()
        self.checks["PID auto"].setChecked(True)
        self.request()

    # simulation
    def scenario(self):
        return sim.Scenario(**{k: w.currentText() if w is self.dist else w.value()
                               for k, w in self.settings.items()})

    def request(self, *_):
        self.generation += 1
        self.cancel.set()  # stops the running job
        self.pool.clear()
        self.runs = {}
        self.timer.start()

    def start(self):
        row = self.list.currentRow()
        try:
            plant = build_plant(self.systems[row])
            chosen = [(n, self.gains.get(n)) for n, c in self.checks.items()
                      if c.isChecked() and (n == "Uncontrolled" or self.gains[n] is not None)]
            jobs = [(n, plant, g) for n, g in chosen]
            name = self.edit.currentText()
            for i, s in enumerate(self.systems):
                if i != row and self.list.item(i).checkState() == QtCore.Qt.Checked:
                    jobs.append((f"#{i + 1} {s['name']}: {name}", build_plant(s), self.gains[name]))
        except ValueError as exc:
            self.fail(exc)
            return
        self.cancel = threading.Event()
        self.pool.start(Job(self.generation, jobs, self.scenario(), self.cancel, self.signals))

    def fail(self, exc):
        self.runs = {}
        self.draw()
        self.statusBar().showMessage(f"Error: {exc}")

    def finished(self, ident, result):
        if ident != self.generation:
            return
        if isinstance(result, Exception):
            self.fail(result)
        else:
            self.runs = result
            self.draw()
            self.statusBar().showMessage("Up to date")

    def curve(self, label, x, y, color, style=QtCore.Qt.SolidLine):
        if label not in self.curves:
            self.curves[label] = self.step.plot(name=label, connect="finite")
        self.curves[label].setData(x, y, pen=pg.mkPen(color, width=2, style=style))
        return label

    def draw(self, *_):
        used, lines = set(), []
        self.pz.clear()
        for angle in (0, 90):
            self.pz.addItem(pg.InfiniteLine(angle=angle))
        metrics = []
        for i, (label, r) in enumerate(self.runs.items()):
            color = COLORS.get(label) or pg.intColor(i)
            used.add(self.curve(label, r["t"], r["y"], color))
            if self.signals_box.isChecked() and label == self.edit.currentText():
                used.add(self.curve("control u", r["t"], r["u"], color, QtCore.Qt.DotLine))
                used.add(self.curve("measured", r["t"], r["measured"], color, QtCore.Qt.DashLine))
            for key, symbol in (("poles", "x"), ("zeros", "o")):
                self.pz.plot(r[key].real, r[key].imag, pen=None, symbol=symbol,
                             symbolPen=color, symbolBrush=None)
            text = lambda a: ", ".join(f"{v:.4g}" for v in a) or "none"
            lines.append(f"{label}: {r['state']}\n poles {text(r['poles'])}\n zeros {text(r['zeros'])}")
            metrics.append(r["metrics"])
        for label in set(self.curves) - used:
            self.step.removeItem(self.curves.pop(label))
        names = list(metrics[0]) if metrics else []
        self.table.setRowCount(len(names))
        self.table.setColumnCount(len(metrics))
        self.table.setVerticalHeaderLabels(names)
        self.table.setHorizontalHeaderLabels(list(self.runs))
        for col, m in enumerate(metrics):
            for row, n in enumerate(names):
                v = m[n]
                self.table.setItem(row, col, W.QTableWidgetItem("n/a" if v is None else f"{v:.4g}"))
        self.info.setPlainText("\n".join(lines))

    # files
    def state(self):
        return dict(systems=self.systems, settings=asdict(self.scenario()), tuning=self.tuning,
                    controllers={n: g and asdict(g) for n, g in self.gains.items()},
                    shown=[n for n, c in self.checks.items() if c.isChecked()])

    def apply(self, d):
        self.systems, self.tuning = d["systems"], d.get("tuning")
        self.gains.update({n: g and PID(**g) for n, g in d["controllers"].items()})
        for k, v in d["settings"].items():
            w = self.settings[k]
            w.setCurrentText(v) if w is self.dist else w.setValue(v)
        for n, c in self.checks.items():
            c.setChecked(n in d["shown"])
        self.show_gains()
        self.refresh_list(0)

    def ask(self, title, default, kind, save=True):
        dialog = W.QFileDialog.getSaveFileName if save else W.QFileDialog.getOpenFileName
        return dialog(self, title, default, kind)[0]

    def open_project(self):
        path = self.ask("Open project", "", "Project (*.json)", save=False)
        if path:
            try:
                self.apply(engine.load_project(path))
            except (OSError, ValueError) as exc:
                self.error("Open project", exc)

    def save_project(self):
        path = self.ask("Save project", "project.json", "Project (*.json)")
        if path:
            try:
                engine.save_project(path, self.state())
            except (OSError, ValueError) as exc:
                self.error("Save project", exc)

    def export(self, what):
        if not self.runs:
            self.error("Export", "No results yet")
            return
        path = self.ask("Export", "response.png" if what == "plot" else f"{what}.csv",
                        "Images (*.png *.svg)" if what == "plot" else "CSV (*.csv)")
        if not path:
            return
        try:
            if what == "csv":
                engine.export_responses(path, self.runs)
            elif what == "metrics":
                engine.export_metrics(path, self.runs)
            elif path.lower().endswith(".svg"):
                self.save_svg(path)
            elif not self.step.grab().save(path, "PNG"):
                raise OSError(f"could not write {path}")
        except OSError as exc:
            self.error("Export", exc)

    def save_svg(self, path):
        svg = QtSvg.QSvgGenerator()
        svg.setFileName(path)
        svg.setSize(self.step.size())
        svg.setViewBox(self.step.rect())
        painter = QtGui.QPainter()
        if not painter.begin(svg):
            raise OSError(f"could not write {path}")
        self.step.render(painter)
        painter.end()

    def theme(self):
        self.dark = not self.dark
        bg, fg = ("#1e2127", "#e0e0e0") if self.dark else ("#ffffff", "#202020")
        W.QApplication.instance().setStyleSheet(f"QWidget {{ background: {bg}; color: {fg}; }}")
        for p in (self.step, self.pz):
            p.setBackground(bg)
            for a in ("left", "bottom"):
                p.getAxis(a).setPen(fg)
                p.getAxis(a).setTextPen(fg)

    def closeEvent(self, event):
        self.timer.stop()
        self.cancel.set()
        self.pool.clear()
        self.pool.waitForDone()
        event.accept()


def main():
    app = W.QApplication(sys.argv)
    app.setStyle("Fusion")
    win = Main()
    win.show()
    sys.exit(app.exec())
