import importlib.util
import sys
import pathlib
# Add repo root to path for all tests
sys.path.insert(0, str(pathlib.Path(__file__).parents[2]))

# tests/Python/pytest.ini makes this directory the rootdir, and pytest loads no
# conftest above it - so tests/conftest.py's no-windows guard must be picked up
# here too. By path, not `from tests.conftest import`: any installed package
# named `tests` would win that import over this repo's directory.
_spec = importlib.util.spec_from_file_location(
    "_fixs_tests_conftest", pathlib.Path(__file__).parents[1] / "conftest.py")
_shared = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_shared)
_no_windows = _shared._no_windows


@__import__("pytest").fixture(autouse=True)
def _window_state_in_tmp(tmp_path, monkeypatch):
    """The FIXS window remembers panels, cars and folders in ~/.fixs/gui_state.json;
    a test that opens it must never write the user's copy."""
    monkeypatch.setenv("FIXS_GUI_STATE", str(tmp_path / "gui_state.json"))
