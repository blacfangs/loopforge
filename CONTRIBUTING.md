# Contributing
Layout: `loopforge/` (engine and `gui.py`), `tests/`, `benchmarks/`, `examples/`, `docs/`.
Keep Qt imports out of the engine, add a numerical reference test for numerical changes,
and run `pip install -e '.[test]' && pytest` before opening a pull request.
Commit style: `feat: ...`, `fix: ...`, `docs: ...`.
