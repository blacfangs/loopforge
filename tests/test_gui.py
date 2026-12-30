import os, time
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import pytest
from PySide6 import QtWidgets
from loopforge.gui import Main


@pytest.fixture
def win(monkeypatch):
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    errors = []
    monkeypatch.setattr(Main, "error", lambda self, title, exc: errors.append(str(exc)))
    w = Main()
    w.errors = errors
    w.show()
    yield w
    w.close()


def wait(w):
    end = time.time() + 10
    w.runs = {}
    w.request()
    while not w.runs and time.time() < end:
        QtWidgets.QApplication.processEvents()
        time.sleep(0.01)
    assert w.runs, w.statusBar().currentMessage()


def test_compare_tune_and_models(win):
    for c in win.checks.values():
        c.setChecked(True)
    win.autotune()
    wait(win)
    assert list(win.runs) == ["Uncontrolled", "P", "PI", "PID", "PID auto"]
    assert win.table.columnCount() == 5 and win.gains["PID auto"].kp == pytest.approx(4.8)
    before = win.runs["P"]["y"].copy()
    win.edit.setCurrentText("P")
    win.spins[0].setValue(5)
    wait(win)
    assert (win.runs["P"]["y"] != before).any()
    win.model.setCurrentIndex(1)
    win.model_changed(1)
    assert "A" in win.systems[0]
    win.list.item(1).setCheckState(win.list.item(1).checkState().Checked)
    win.duplicate()
    win.delete()
    wait(win)
    win.theme()


def test_files_and_errors(win, monkeypatch, tmp_path):
    wait(win)
    target = {}
    monkeypatch.setattr(win, "ask", lambda *a, **k: target["path"])
    for what, name in (("plot", "a.png"), ("plot", "a.svg"), ("csv", "a.csv"), ("metrics", "m.csv")):
        target["path"] = str(tmp_path / name)
        win.export(what)
        assert (tmp_path / name).stat().st_size > 0
    target["path"] = str(tmp_path / "p.json")
    win.spins[0].setValue(7)
    win.save_project()
    win.spins[0].setValue(1)
    win.open_project()
    assert win.gains["PID"].kp == 7 and not win.errors
    target["path"] = str(tmp_path / "missing" / "a.png")
    wait(win)
    win.export("plot")
    win.open_project()
    assert len(win.errors) == 2
