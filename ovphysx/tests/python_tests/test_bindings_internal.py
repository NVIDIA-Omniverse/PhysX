# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

# @implements REQ-PACKAGING-BUILDNUM-001
# @covers AC-7

# @implements REQ-PYTHON-OVSTAGE-LOAD-001
# @covers AC-1 AC-2 AC-3 AC-4

"""Tests for internal _bindings module.

Covers low-level ctypes bindings, library loading helpers, and the invalid-handle
sentinel constant that live in _bindings (not in types.py).

Enum value coverage (TensorType, ApiStatus, LogLevel, BindingPrimMode)
is handled by test_types_sync.py and test_module_exports.py.
"""

import importlib.metadata
import os
import subprocess
import sys
import textwrap
from types import SimpleNamespace

import pytest


def _make_fake_ovstage_runtime(tmp_path, monkeypatch, bindings):
    package_dir = tmp_path / "ovstage"
    plugins_dir = package_dir / "bin" / "plugins"
    plugins_dir.mkdir(parents=True)
    package_file = package_dir / "__init__.py"
    package_file.write_text("", encoding="utf-8")
    # ovstage's own dependency closure (its namespaced USD monolith, TBB, ...)
    # lives beside it. ovphysx must not preload any of it, only libovstage.
    usd_path = plugins_dir / "libov_25.11usd_ms.so"
    ovstage_path = package_dir / "bin" / "libovstage.so"
    usd_path.write_bytes(b"fake usd runtime")
    ovstage_path.write_bytes(b"fake ovstage runtime")

    monkeypatch.setitem(sys.modules, "ovstage", SimpleNamespace(__file__=str(package_file)))
    monkeypatch.setattr(bindings, "_prefer_ovstage_runtime_dir", lambda _path: None)
    monkeypatch.setattr(bindings, "_runtime_library_handles", [])
    return usd_path, ovstage_path


@pytest.mark.skipif(sys.platform != "linux", reason="RTLD_NOLOAD regression is Linux-only")
def test_preload_ovstage_runtime_reuses_already_loaded_library(monkeypatch, tmp_path):
    from ovphysx import _bindings

    _usd_path, ovstage_path = _make_fake_ovstage_runtime(tmp_path, monkeypatch, _bindings)
    ovstage_handle = object()
    calls = []

    def fake_cdll(path, mode):
        path = os.fspath(path)
        calls.append((path, mode))
        assert os.path.basename(path) == ovstage_path.name, f"ovphysx must only preload libovstage, got {path}"
        return ovstage_handle

    monkeypatch.setattr(_bindings.ctypes, "CDLL", fake_cdll)

    _bindings._preload_ovstage_runtime_deps()

    probe_mode = os.RTLD_NOW | os.RTLD_NOLOAD | os.RTLD_GLOBAL
    assert calls == [(ovstage_path.name, probe_mode)]
    assert _bindings._runtime_library_handles == [ovstage_handle]


@pytest.mark.skipif(sys.platform != "linux", reason="RTLD_NOLOAD regression is Linux-only")
def test_preload_ovstage_runtime_falls_back_after_soname_probe(monkeypatch, tmp_path):
    from ovphysx import _bindings

    _usd_path, ovstage_path = _make_fake_ovstage_runtime(tmp_path, monkeypatch, _bindings)
    ovstage_handle = object()
    calls = []

    def fake_cdll(path, mode):
        path = os.fspath(path)
        calls.append((path, mode))
        if not os.path.isabs(path):
            raise OSError(f"{path} is not loaded")
        assert path == str(ovstage_path), f"ovphysx must only preload libovstage, got {path}"
        return ovstage_handle

    monkeypatch.setattr(_bindings.ctypes, "CDLL", fake_cdll)

    _bindings._preload_ovstage_runtime_deps()

    probe_mode = os.RTLD_NOW | os.RTLD_NOLOAD | os.RTLD_GLOBAL
    assert calls == [
        (ovstage_path.name, probe_mode),
        (str(ovstage_path), os.RTLD_GLOBAL),
    ]
    assert _bindings._runtime_library_handles == [ovstage_handle]


def test_platform_lib_names():
    from ovphysx._bindings import _platform_lib_names

    lib_names = _platform_lib_names()
    assert isinstance(lib_names, list)
    assert len(lib_names) > 0
    if sys.platform == "win32":
        assert "ovphysx.dll" in lib_names
    else:
        assert "libovphysx.so" in lib_names


def test_invalid_handle_constant():
    from ovphysx._bindings import OVPHYSX_INVALID_HANDLE

    assert isinstance(OVPHYSX_INVALID_HANDLE, int)
    assert OVPHYSX_INVALID_HANDLE == 0


def test_bundled_lib_path():
    from ovphysx._bindings import _bundled_lib_path

    path = _bundled_lib_path()
    if path is not None:
        assert isinstance(path, str)
        assert len(path) > 0


def _no_installed_ovphysx_metadata(_name):
    raise importlib.metadata.PackageNotFoundError


def _prepare_wheel_load(monkeypatch, tmp_path, bindings, native):
    """Point _load_library at a fake wheel library and record the native load."""
    library_name = bindings._platform_lib_names()[0]
    wheel_path = str(tmp_path / "ovphysx" / "lib" / library_name)
    monkeypatch.delenv("OVPHYSX_LIB", raising=False)
    monkeypatch.setattr(bindings, "_bundled_lib_path", lambda: wheel_path)
    monkeypatch.setattr(bindings, "_wheel_lib_path", lambda: wheel_path)
    monkeypatch.setattr(bindings, "_preload_ovstage_runtime_deps", lambda: None)
    monkeypatch.setattr(bindings, "_preload_windows_cpp_runtime", lambda: None)
    monkeypatch.setattr(bindings, "_add_dll_directory", lambda _path: None)
    monkeypatch.setattr(bindings, "_prefer_ovstage_runtime_dir", lambda _path: None)
    monkeypatch.setattr(bindings, "_ovstage_bin_dir", lambda _pkg_dir: str(tmp_path))
    monkeypatch.setattr(bindings, "_NativeLibrary", native)
    return wheel_path


def _declare_ovstage(monkeypatch, requirement, installed):
    """Stub distribution metadata for the ovphysx ovstage pin."""

    def requires(name):
        if name == "ovphysx":
            return [requirement] if requirement is not None else []
        raise importlib.metadata.PackageNotFoundError

    def version(name):
        if name == "ovstage":
            if installed is None:
                raise importlib.metadata.PackageNotFoundError
            return installed
        raise importlib.metadata.PackageNotFoundError

    monkeypatch.setattr(importlib.metadata, "requires", requires)
    monkeypatch.setattr(importlib.metadata, "version", version)


def test_load_library_preserves_wheel_dependencies_for_bundled_override(monkeypatch, tmp_path):
    from ovphysx import _bindings

    wheel_path = str(tmp_path / "ovphysx" / "lib" / _bindings._platform_lib_names()[0])
    loaded_library = object()
    preload_calls = []

    monkeypatch.setattr(importlib.metadata, "requires", _no_installed_ovphysx_metadata)
    monkeypatch.setenv("OVPHYSX_LIB", wheel_path)
    monkeypatch.setattr(_bindings, "_bundled_lib_path", lambda: wheel_path)
    monkeypatch.setattr(_bindings, "_wheel_lib_path", lambda: wheel_path)
    monkeypatch.setattr(_bindings, "_preload_ovstage_runtime_deps", lambda: preload_calls.append(True))
    monkeypatch.setattr(_bindings, "_preload_windows_cpp_runtime", lambda: None)
    monkeypatch.setattr(_bindings, "_add_dll_directory", lambda _path: None)
    monkeypatch.setattr(_bindings, "_prefer_ovstage_runtime_dir", lambda _path: None)
    monkeypatch.setattr(_bindings, "_NativeLibrary", lambda _path: loaded_library)

    assert _bindings._load_library() is loaded_library
    assert preload_calls == [True]


def test_load_library_keeps_external_override_isolated(monkeypatch, tmp_path):
    from ovphysx import _bindings

    library_name = _bindings._platform_lib_names()[0]
    wheel_path = str(tmp_path / "wheel" / "ovphysx" / "lib" / library_name)
    external_path = tmp_path / "sdk" / "lib" / library_name
    loaded_library = object()
    preload_calls = []
    preferred_runtime_dirs = []

    ovstage_bin = str(tmp_path / "ovstage" / "bin")

    monkeypatch.setenv("OVPHYSX_LIB", str(external_path))
    monkeypatch.setattr(_bindings, "_bundled_lib_path", lambda: wheel_path)
    monkeypatch.setattr(_bindings, "_wheel_lib_path", lambda: wheel_path)
    monkeypatch.setattr(_bindings, "_preload_ovstage_runtime_deps", lambda: preload_calls.append(True))
    monkeypatch.setattr(_bindings, "_preload_windows_cpp_runtime", lambda: None)
    monkeypatch.setattr(_bindings, "_add_dll_directory", lambda _path: None)
    monkeypatch.setattr(_bindings, "_prefer_ovstage_runtime_dir", preferred_runtime_dirs.append)
    monkeypatch.setattr(_bindings, "_ovstage_bin_dir", lambda _pkg_dir: ovstage_bin)
    monkeypatch.setattr(_bindings, "_NativeLibrary", lambda _path: loaded_library)

    assert _bindings._load_library() is loaded_library
    assert preload_calls == []
    # The ovstage DLL directory is only registered on Windows.
    expected_dirs = [str(external_path.parent)]
    if sys.platform == "win32":
        expected_dirs.append(ovstage_bin)
    assert preferred_runtime_dirs == expected_dirs


def test_load_library_rejects_mismatched_ovstage_pin(monkeypatch, tmp_path):
    from ovphysx import _bindings

    loaded = []
    preloaded = []
    _prepare_wheel_load(monkeypatch, tmp_path, _bindings, lambda path: loaded.append(path))
    monkeypatch.setattr(_bindings, "_preload_ovstage_runtime_deps", lambda: preloaded.append(True))
    _declare_ovstage(monkeypatch, "ovstage==0.4.0.20", "0.4.0.10")

    with pytest.raises(OSError, match="Reinstall the pinned ovstage") as exc_info:
        _bindings._load_library()

    message = str(exc_info.value)
    assert "ovstage 0.4.0.10" in message
    assert "ovstage==0.4.0.20" in message
    assert loaded == []
    assert preloaded == []


def test_load_library_rejects_missing_ovstage(monkeypatch, tmp_path):
    from ovphysx import _bindings

    loaded = []
    preloaded = []
    _prepare_wheel_load(monkeypatch, tmp_path, _bindings, lambda path: loaded.append(path))
    monkeypatch.setattr(_bindings, "_preload_ovstage_runtime_deps", lambda: preloaded.append(True))
    _declare_ovstage(monkeypatch, "ovstage==0.4.0.20", None)

    with pytest.raises(OSError, match="Reinstall the pinned ovstage") as exc_info:
        _bindings._load_library()

    message = str(exc_info.value)
    assert "ovstage is not installed" in message
    assert "ovstage==0.4.0.20" in message
    assert loaded == []
    assert preloaded == []


def test_load_library_accepts_matching_ovstage_pin(monkeypatch, tmp_path):
    from ovphysx import _bindings

    loaded_library = object()
    loaded = []

    def load(path):
        loaded.append(path)
        return loaded_library

    _prepare_wheel_load(monkeypatch, tmp_path, _bindings, load)
    _declare_ovstage(monkeypatch, "ovstage==0.4.0.20", "0.4.0.20")

    assert _bindings._load_library() is loaded_library
    assert loaded


def test_load_library_continues_without_ovphysx_metadata(monkeypatch, tmp_path):
    from ovphysx import _bindings

    loaded_library = object()
    _prepare_wheel_load(monkeypatch, tmp_path, _bindings, lambda _path: loaded_library)
    monkeypatch.setattr(importlib.metadata, "requires", _no_installed_ovphysx_metadata)

    assert _bindings._load_library() is loaded_library


@pytest.mark.parametrize(
    "requirement",
    [
        "packaging>=20",
        'ovstage==0.4.0.20; sys_platform == "nonexistent"',
    ],
)
def test_load_library_skips_inapplicable_ovstage_requirement(monkeypatch, tmp_path, requirement):
    from ovphysx import _bindings

    loaded_library = object()
    _prepare_wheel_load(monkeypatch, tmp_path, _bindings, lambda _path: loaded_library)
    _declare_ovstage(monkeypatch, requirement, "0.4.0.10")

    assert _bindings._load_library() is loaded_library


def test_load_library_applies_pin_when_override_names_wheel_library(monkeypatch, tmp_path):
    from ovphysx import _bindings

    loaded = []
    wheel_path = _prepare_wheel_load(monkeypatch, tmp_path, _bindings, lambda path: loaded.append(path))
    monkeypatch.setenv("OVPHYSX_LIB", wheel_path)
    _declare_ovstage(monkeypatch, "ovstage==0.4.0.20", "0.4.0.10")

    with pytest.raises(OSError, match="Reinstall the pinned ovstage"):
        _bindings._load_library()

    assert loaded == []


def test_load_library_ignores_wheel_pin_for_external_override(monkeypatch, tmp_path):
    from ovphysx import _bindings

    loaded_library = object()
    _prepare_wheel_load(monkeypatch, tmp_path, _bindings, lambda _path: loaded_library)
    monkeypatch.setenv("OVPHYSX_LIB", str(tmp_path / "sdk" / _bindings._platform_lib_names()[0]))
    _declare_ovstage(monkeypatch, "ovstage==0.4.0.20", "0.4.0.10")

    assert _bindings._load_library() is loaded_library


@pytest.mark.parametrize(
    "failure, expects_reinstall",
    [
        ("undefined symbol: ovstage_instancing_get_instance_roots_batch", True),
        ("file too short", False),
    ],
)
def test_load_library_reports_bundled_failure(monkeypatch, tmp_path, failure, expects_reinstall):
    from ovphysx import _bindings

    def fail(_path):
        raise OSError(failure)

    _prepare_wheel_load(monkeypatch, tmp_path, _bindings, fail)
    _declare_ovstage(monkeypatch, "ovstage==0.4.0.20", "0.4.0.20")

    with pytest.raises(OSError) as exc_info:
        _bindings._load_library()

    message = str(exc_info.value)
    assert f"Bundled load failed: {failure}" in message
    if expects_reinstall:
        assert "Reinstall the pinned ovstage" in message
        assert "set OVPHYSX_LIB" not in message
        assert isinstance(exc_info.value.__cause__, OSError)
    else:
        assert "set OVPHYSX_LIB" in message
        assert "Reinstall the pinned ovstage" not in message


@pytest.mark.parametrize("missing_symbol,native_version", [
    ("ovphysx_create_instance_with_args", "0.6.4.72118723"),
    ("ovphysx_set_log_level", "matching"),
    ("ovphysx_internal_omnipvd_recording_options_sizeof", "matching"),
    ("ovphysx_get_version_string", None),
])
def test_missing_native_symbol_reports_versions(missing_symbol, native_version):
    """A fresh bootstrap must diagnose unavailable APIs before creating an instance."""
    code = textwrap.dedent(f"""
        import ctypes
        import ovphysx

        native_version = {native_version!r}
        if native_version == "matching":
            native_version = ovphysx.__version__
        original_lookup = ctypes.CDLL.__getattr__
        selected_libraries = []

        def lookup(library, name):
            if name == {missing_symbol!r}:
                selected_libraries.append(library._name)
                raise AttributeError("missing " + name)
            if name == "ovphysx_get_version_string":
                return lambda: native_version.encode()
            return original_lookup(library, name)

        ctypes.CDLL.__getattr__ = lookup
        try:
            from ovphysx import PhysX
        except RuntimeError as exc:
            message = str(exc)
            assert {missing_symbol!r} in message, message
            assert "library '" + selected_libraries[0] + "'" in message, message
            assert "Python: '" + ovphysx.__version__ + "'" in message, message
            assert "native: '" + (native_version or "unavailable") + "'" in message, message
            assert "set OVPHYSX_LIB to the matching library" in message, message
            assert isinstance(exc.__cause__, AttributeError)
        else:
            raise AssertionError("Missing native symbol did not stop bootstrap")
    """)
    result = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=60)
    assert result.returncode == 0, result.stdout + result.stderr


@pytest.mark.parametrize("name", ["__missing_attribute__", "ovphysx_query_shared_dictionary"])
def test_missing_optional_attribute_keeps_attribute_error(name):
    from ovphysx import _bindings

    with pytest.raises(AttributeError):
        getattr(_bindings._lib, name)
    assert not hasattr(_bindings._lib, name)


# @implements REQ-PYTHON-OMNIPVD-CAPTURE-001
# @covers AC-4
def test_recording_options_reject_old_layout_with_same_size():
    """An older options struct can have the same size but no wait field."""
    code = textwrap.dedent("""
        import ctypes
        original_lookup = ctypes.CDLL.__getattr__

        def lookup(library, name):
            if name == "ovphysx_internal_omnipvd_recording_options_offset":
                return lambda field: ctypes.c_size_t(-1).value
            return original_lookup(library, name)

        ctypes.CDLL.__getattr__ = lookup
        try:
            from ovphysx import PhysX
        except RuntimeError as exc:
            assert "recording options ABI mismatch" in str(exc), str(exc)
        else:
            raise AssertionError("Old recording options layout did not stop bootstrap")
    """)
    result = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=60)
    assert result.returncode == 0, result.stdout + result.stderr
