# SPDX-License-Identifier: MIT
"""baseline1_gates.load() from an installed workspace (#182).

colcon installs the Python package to site-packages and config/ to share/openamrobot_build1_scene, so the file beside
the module's parent folder does not exist there. These tests copy the real module into that layout, give it a fake
ament index, and check that load() finds the installed config. No ROS needed.
"""
import importlib.util
import json
import os
import shutil
import sys
import types

import pytest

from openamrobot_build1_scene import baseline1_gates

PACKAGE = "openamrobot_build1_scene"
SOURCE_CONFIG = baseline1_gates.GATES_FILE


def _installed_copy(root):
    """The module as colcon installs it: site-packages/<package>/baseline1_gates.py, no config/ beside it."""
    site = root / "lib" / "python3" / "site-packages" / PACKAGE
    site.mkdir(parents=True)
    shutil.copy(baseline1_gates.__file__, site / "baseline1_gates.py")
    spec = importlib.util.spec_from_file_location("installed_baseline1_gates", site / "baseline1_gates.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    assert not os.path.exists(module.GATES_FILE), "the installed copy must not see the source config"
    return module


def _share(root):
    """share/<package>/config/baseline1_gates.json, as install(DIRECTORY config ...) puts it."""
    share = root / "share" / PACKAGE
    (share / "config").mkdir(parents=True)
    shutil.copy(SOURCE_CONFIG, share / "config" / "baseline1_gates.json")
    return share


def _fake_ament_index(monkeypatch, share):
    packages = types.ModuleType("ament_index_python.packages")

    def get_package_share_directory(name):
        assert name == PACKAGE
        return str(share)

    packages.get_package_share_directory = get_package_share_directory
    parent = types.ModuleType("ament_index_python")
    parent.packages = packages
    monkeypatch.setitem(sys.modules, "ament_index_python", parent)
    monkeypatch.setitem(sys.modules, "ament_index_python.packages", packages)


def _no_ament_index(monkeypatch):
    monkeypatch.setitem(sys.modules, "ament_index_python", None)
    monkeypatch.setitem(sys.modules, "ament_index_python.packages", None)


def _source_config():
    with open(SOURCE_CONFIG, encoding="utf-8") as f:
        return json.load(f)


def test_an_installed_module_reads_the_gates_from_the_package_share(tmp_path, monkeypatch):
    installed = _installed_copy(tmp_path)
    _fake_ament_index(monkeypatch, _share(tmp_path))

    assert installed.load() == _source_config()


def test_the_source_tree_is_read_first_when_it_is_there(tmp_path, monkeypatch):
    # A share with different content: the source config must win.
    share = _share(tmp_path)
    (share / "config" / "baseline1_gates.json").write_text('{"from": "share"}', encoding="utf-8")
    _fake_ament_index(monkeypatch, share)

    assert baseline1_gates.load() == _source_config()


def test_the_source_tree_works_without_an_ament_index(monkeypatch):
    _no_ament_index(monkeypatch)

    assert baseline1_gates.load() == _source_config()


def test_no_source_and_no_ament_index_is_a_clear_file_not_found(tmp_path, monkeypatch):
    # The ament index is blocked before the import: the module itself must not import ROS.
    _no_ament_index(monkeypatch)
    installed = _installed_copy(tmp_path)

    with pytest.raises(FileNotFoundError, match="baseline1_gates.json"):
        installed.load()


def test_a_given_path_is_read_as_it_is_with_no_fallback(tmp_path, monkeypatch):
    _fake_ament_index(monkeypatch, _share(tmp_path))
    own = tmp_path / "own_gates.json"
    own.write_text('{"own": true}', encoding="utf-8")

    assert baseline1_gates.load(str(own)) == {"own": True}
    with pytest.raises(FileNotFoundError):
        baseline1_gates.load(str(tmp_path / "missing.json"))
