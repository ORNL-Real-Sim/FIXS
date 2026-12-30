"""Is an installed library map the version the release publishes today?

A download records the release digest of the exact asset it fetched, an install
stamps the map with it, and run_cosim compares that stamp with the release before
the co-sim starts. No CARLA, gh or network: gh and the release are faked.
"""
import os
import sys
import types

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "..", "Carla"))
import import_map  # noqa: E402
import run_cosim  # noqa: E402

OLD, NEW = "sha256:0ld0", "sha256:9ew9"


def _fake_release(monkeypatch, digests):
    """gh that downloads any named asset as a small file, with these published digests."""
    monkeypatch.setattr(import_map, "_require_gh", lambda: "gh")

    def call(cmd, *a, **k):
        dest = cmd[cmd.index("-D") + 1]
        name = cmd[cmd.index("-p") + 1]
        open(os.path.join(dest, name), "wb").write(b"x")
        return 0
    monkeypatch.setattr(import_map.subprocess, "call", call)
    monkeypatch.setattr(import_map, "_release_asset_sha",
                        lambda repo, tag, pattern: digests.get(pattern))


@pytest.mark.parametrize("asset,suffix", [("m.zip", ".zip"), ("m_cooked.tar.gz", ".tar.gz")])
def test_exact_name_download_records_its_digest(monkeypatch, tmp_path, asset, suffix):
    """Exact asset names used to return before anything was recorded, so no map had a stamp."""
    monkeypatch.setenv("FIXS_MAP_CACHE", str(tmp_path))
    _fake_release(monkeypatch, {asset: NEW})
    path = import_map._download_release_asset("r", "t", asset, suffix, cache_name="m")
    assert import_map.read_asset_sha(path) == NEW
    # The map-level note stays the bundle's; a cook download must not overwrite it.
    assert import_map.read_cached_sha("m") == (NEW if suffix == ".zip" else None)


def test_cook_download_leaves_the_bundle_note_alone(monkeypatch, tmp_path):
    monkeypatch.setenv("FIXS_MAP_CACHE", str(tmp_path))
    _fake_release(monkeypatch, {"m.zip": OLD, "m_cooked.tar.gz": NEW})
    import_map._download_release_asset("r", "t", "m.zip", ".zip", cache_name="m")
    tar = import_map._download_release_asset("r", "t", "m_cooked.tar.gz", ".tar.gz", cache_name="m")
    assert import_map.read_cached_sha("m") == OLD
    assert import_map.read_asset_sha(tar) == NEW


def test_packaged_install_is_stamped_with_the_cook_digest(monkeypatch, tmp_path):
    """Not the zip's: the release's cook is what a packaged install is compared with."""
    root = tmp_path / "carla"
    (root / "m").mkdir(parents=True)
    tar = tmp_path / "m_cooked.tar.gz"
    tar.write_bytes(b"x")
    import_map._write_asset_sha(str(tar), NEW)
    import_map._write_sha(str(tmp_path), OLD)       # the bundle note beside it
    monkeypatch.setattr(import_map, "cooked_name_in_tar", lambda p: "m")
    monkeypatch.setattr(import_map, "install_cooked", lambda *a, **k: "m")
    monkeypatch.setattr(import_map, "cooked_content_dir", lambda c, n, mode=None: str(root / n))
    import_map.install_precooked(str(root), "m", local=str(tar))
    assert import_map._read_sha(str(root / "m")) == NEW


#        installed published  verdict
FRESH = [(None,     NEW,      "unrecorded"),
         (NEW,      None,     "unknown"),
         (NEW,      NEW,      "current"),
         (OLD,      NEW,      "stale")]


@pytest.mark.parametrize("have,want,verdict", FRESH)
def test_map_freshness(monkeypatch, have, want, verdict):
    monkeypatch.setattr(import_map, "cooked_sha", lambda *a, **k: have)
    monkeypatch.setattr(import_map, "_release_asset_sha", lambda *a: want)
    assert import_map.map_freshness("/c", "m", "packaged", "r", "t", "a")[0] == verdict


ENT = {"map_name": "m", "release": "t", "asset": "m.zip"}


def _run(monkeypatch, capsys, verdict, mode="packaged", interactive=False, answer="",
         ent=ENT, installed=True, console=True):
    seen = {}

    def fresh(carla_root, name, m, repo, tag, asset):
        seen["asset"] = asset
        return verdict, OLD, NEW
    monkeypatch.setattr(import_map, "map_freshness", fresh)
    monkeypatch.setattr(import_map, "resolve_cooked_map",
                        lambda *a, **k: ("m", "/Game/m") if installed else None)
    monkeypatch.setattr(run_cosim, "_interactive", lambda args: interactive)
    monkeypatch.setattr(run_cosim, "_stdin_is_console", lambda: console)

    def ask(*_):
        if answer is EOFError:
            raise EOFError
        return answer
    monkeypatch.setattr("builtins.input", ask)
    out = run_cosim._map_outdated(types.SimpleNamespace(), {"mode": mode, "carla_root": "/c"},
                                  "m", ent, "r")
    return out, capsys.readouterr().out, seen.get("asset")


def test_stale_interactive_default_updates(monkeypatch, capsys):
    out, text, _ = _run(monkeypatch, capsys, "stale", interactive=True, answer="")
    assert out is True and "OUT OF DATE" in text


def test_stale_interactive_no_keeps_the_installed_map(monkeypatch, capsys):
    out, text, _ = _run(monkeypatch, capsys, "stale", interactive=True, answer="n")
    assert out is False and "running the installed version" in text


def test_stale_without_a_terminal_warns_and_names_the_fix(monkeypatch, capsys):
    out, text, _ = _run(monkeypatch, capsys, "stale")
    assert out is False and "OUT OF DATE" in text and "--reimport" in text


def test_stale_with_stdin_from_nul_does_not_prompt(monkeypatch, capsys):
    """On Windows `< NUL` passes isatty(); asking there hit EOF and killed the run."""
    out, text, _ = _run(monkeypatch, capsys, "stale", interactive=True, console=False,
                        answer=EOFError)
    assert out is False and "--reimport" in text and "Traceback" not in text


def test_eof_at_the_prompt_keeps_the_installed_map(monkeypatch, capsys):
    out, _, _ = _run(monkeypatch, capsys, "stale", interactive=True, answer=EOFError)
    assert out is False


@pytest.mark.parametrize("verdict,phrase", [("current", "current version"),
                                            ("unrecorded", "--reimport once"),
                                            ("unknown", "could not reach")])
def test_other_verdicts_never_update(monkeypatch, capsys, verdict, phrase):
    out, text, _ = _run(monkeypatch, capsys, verdict, interactive=True, answer="y")
    assert out is False and phrase in text


def test_asset_compared_is_the_one_this_flavour_installs(monkeypatch, capsys):
    """A source build is cooked from the zip; a packaged CARLA installs the OS's cook."""
    assert _run(monkeypatch, capsys, "current", mode="source")[2] == "m.zip"
    assert _run(monkeypatch, capsys, "current", mode="packaged")[2] == \
        import_map.catalog_cooked_asset(ENT)


@pytest.mark.parametrize("ent,installed", [(None, True), (ENT, False)])
def test_silent_for_local_maps_and_maps_not_installed_yet(monkeypatch, capsys, ent, installed):
    out, text, _ = _run(monkeypatch, capsys, "stale", ent=ent, installed=installed)
    assert out is False and text == ""
