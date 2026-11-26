# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

# @implements REQ-CAPI-DETACH-001
# @covers AC-3 AC-4 AC-6
# @implements REQ-PYTHON-READ-001
# @covers AC-4 AC-10
# @implements REQ-PYTHON-FRAME-001
# @covers AC-1
# @implements REQ-PYTHON-OMNIPVD-CAPTURE-001
# @covers AC-2 AC-3 AC-4

# @implements REQ-CAPI-CONTACT-003
# @covers AC-1 AC-2 AC-3
#
# @implements REQ-CAPI-READ-CONTACT-002
# @covers AC-3

# @implements REQ-PYTHON-TASK-001
# @covers AC-1 AC-2 AC-3 AC-4 AC-5 AC-6 AC-11
# @implements REQ-CAPI-OVD-NAMES-001
# @covers AC-1 AC-2 AC-3 AC-4

# @implements REQ-PYTHON-BINDING-DEVICE-001
# @covers AC-1

# @implements REQ-PYTHON-OMNIPVD-LATE-001
# @covers AC-4

# @implements REQ-PACKAGING-CLOSURE-001
# @covers AC-2
# @implements REQ-CAPI-CONTACT-002
# @covers AC-2 AC-3
# @implements REQ-CAPI-CONTACT-001
# @covers AC-5 AC-6 AC-7
# @implements REQ-CAPI-SDF-001
# @covers AC-4
# @implements REQ-PACKAGING-BUILDNUM-001
# @covers AC-7

# @implements REQ-PYTHON-OVSTAGE-LOAD-001
# @covers AC-1 AC-2 AC-3 AC-4

"""Low-level ctypes bindings for the ovphysx library.

This module handles library loading and defines C structures and function prototypes.
"""

import ctypes
import importlib
import importlib.metadata
import importlib.util
import logging
import os
import sys
from ctypes import (
    POINTER,
    c_bool,
    c_char_p,
    c_double,
    c_float,
    c_int,
    c_int32,
    c_int64,
    c_size_t,
    c_uint8,
    c_uint16,
    c_uint32,
    c_uint64,
    c_void_p,
)
from importlib import resources as importlib_resources
from typing import Callable

_logger = logging.getLogger(__name__)
_dll_directory_handles: list[object] = []
_runtime_library_handles: list[object] = []


class _NativeLibrary(ctypes.CDLL):
    """Include package and native versions when a required API is unavailable."""

    def __getattr__(self, name):
        try:
            return super().__getattr__(name)
        except AttributeError as exc:
            if not name.startswith("ovphysx_") or not self.__dict__.get("_binding_required_api", False):
                raise
            from . import __version__

            # Use the base lookup so a missing version export cannot recurse.
            try:
                get_version = super().__getattr__("ovphysx_get_version_string")
            except AttributeError:
                native_version = "unavailable"
            else:
                get_version.restype = c_char_p
                get_version.argtypes = []
                native_version = (get_version() or b"").decode("utf-8", errors="replace") or "unavailable"
            raise RuntimeError(
                f"ovphysx native library '{self._name}' is missing required symbol '{name}'. "
                f"Python: '{__version__}', native: '{native_version}'. "
                "Reinstall the wheel or set OVPHYSX_LIB to the matching library."
            ) from exc


def _preload_windows_cpp_runtime() -> None:
    """Load the system MSVC C++ runtime before dependency search paths can shadow it."""
    if sys.platform != "win32":
        return
    system_root = os.environ.get("SystemRoot", r"C:\Windows")
    runtime_path = os.path.join(system_root, "System32", "msvcp140.dll")
    if not os.path.isfile(runtime_path):
        return
    try:
        _runtime_library_handles.append(ctypes.WinDLL(runtime_path))
        _logger.debug("Preloaded system MSVC C++ runtime: %s", runtime_path)
    except OSError as exc:
        _logger.debug("Could not preload system MSVC C++ runtime %s: %s", runtime_path, exc)


def _add_dll_directory(path: str) -> None:
    if os.path.isdir(path):
        _dll_directory_handles.append(os.add_dll_directory(path))
        _logger.debug("Added DLL directory: %s", path)


def _ovstage_bin_dir(pkg_dir: str) -> str:
    """ovstage runtime dir. find_spec locates the package without importing it."""
    hint = os.environ.get("OVSTAGE_LIBRARY_PATH_HINT")
    if hint and os.path.isdir(hint):
        return hint
    spec = importlib.util.find_spec("ovstage")
    if spec is not None and spec.origin:
        return os.path.join(os.path.dirname(spec.origin), "bin")
    return os.path.join(os.path.dirname(pkg_dir), "ovstage", "bin")


def _prefer_ovstage_runtime_dir(path: str) -> None:
    """Make ovstage's Python loader reuse the ovstage runtime paired with ovphysx."""
    if not path:
        return
    lib_name = "ovstage.dll" if sys.platform == "win32" else "libovstage.so"
    if not os.path.exists(os.path.join(path, lib_name)):
        return
    os.environ.setdefault("OVSTAGE_LIBRARY_PATH_HINT", path)
    try:
        ovstage_bindings = importlib.import_module("ovstage._src.bindings")
        if not getattr(ovstage_bindings, "OVSTAGE_LIBRARY_PATH_HINT", None):
            ovstage_bindings.OVSTAGE_LIBRARY_PATH_HINT = path
    except Exception as exc:  # noqa: BLE001 -- best-effort hint; ovstage import is optional
        _logger.debug("Could not hint ovstage runtime dir to %s: %s", path, exc)


def _reuse_loaded_runtime_dependency(path: str) -> bool:
    """Promote and retain an already-loaded Linux dependency by SONAME."""
    if sys.platform != "linux" or not hasattr(os, "RTLD_NOLOAD"):
        return False
    mode = os.RTLD_NOW | os.RTLD_NOLOAD | os.RTLD_GLOBAL
    try:
        handle = ctypes.CDLL(os.path.basename(path), mode=mode)
    except OSError:
        return False
    _runtime_library_handles.append(handle)
    _logger.debug("Reusing already-loaded runtime dependency: %s", os.path.basename(path))
    return True


def _preload_ovstage_runtime_deps() -> None:
    """Preload libovstage so libovphysx's cross-wheel dependency resolves.

    In the two-wheel split the slim ovphysx wheel does not bundle libovstage.
    libovphysx.so links it (NEEDED libovstage.so) and it ships in the
    separately-installed ovstage wheel under ``site-packages/ovstage/bin``. On
    Linux the ELF loader resolves NEEDED entries via libovphysx's RPATH ($ORIGIN),
    which cannot reach a sibling Python package, so ``import ovphysx`` would fail
    with "libovstage.so not found". Preload it here (RTLD_GLOBAL) so the loader
    binds libovphysx's NEEDED entry to the already-mapped object by soname.
    libovstage's own dependency closure (its namespaced USD runtime, TBB, ...)
    resolves through libovstage's RUNPATH. ovphysx knows nothing about it.

    Best-effort and Linux-only: Windows uses os.add_dll_directory in _load_library,
    and external SDK/dev overrides resolve these via the install tree's own RPATH.
    """
    if sys.platform == "win32":
        return
    try:
        import ovstage  # noqa: PLC0415 -- optional runtime dependency
    except Exception as exc:  # noqa: BLE001
        _logger.debug("ovstage not importable; skipping ovstage runtime preload: %s", exc)
        return
    ov_bin = os.path.join(os.path.dirname(ovstage.__file__), "bin")
    if not os.path.isdir(ov_bin):
        return
    _prefer_ovstage_runtime_dir(ov_bin)
    dep = os.path.join(ov_bin, "libovstage.so")
    if os.path.exists(dep) and not _reuse_loaded_runtime_dependency(dep):
        try:
            _runtime_library_handles.append(ctypes.CDLL(dep, mode=os.RTLD_GLOBAL))
            _logger.debug("Preloaded ovstage runtime dependency: %s", dep)
        except OSError as exc:
            _logger.debug("Could not preload ovstage runtime dependency %s: %s", dep, exc)


from .dlpack import (
    DLDataType,
    DLDataTypeCode,
    DLDevice,
    DLDeviceType,
    DLManagedTensor,
    DLTensor,
)

# Invalid handle sentinel (matches OVPHYSX_INVALID_HANDLE in ovphysx_types.h)
OVPHYSX_INVALID_HANDLE = 0


def _platform_lib_names() -> list[str]:
    """Return candidate shared library names for the current platform (Windows or Linux)."""
    if sys.platform == "win32":
        return ["ovphysx.dll"]
    return ["libovphysx.so"]


def _bundled_lib_path() -> str | None:
    candidates = _platform_lib_names()

    pkg_files = importlib_resources.files(__package__)

    # Check lib/ subdirectory first (wheel structure matches _install/)
    for name in candidates:
        p = pkg_files / "lib" / name
        try:
            with importlib_resources.as_file(p) as fp:
                if fp.exists():
                    return str(fp)
        except FileNotFoundError:
            continue
        except Exception:
            continue

    # Fallbacks for development/editable installs
    base_dir = os.path.dirname(__file__)

    # lib/ subdirectory (wheel structure)
    for name in candidates:
        p = os.path.join(base_dir, "lib", name)
        if os.path.exists(p):
            return p

    # deps/ subdirectory (legacy)
    for name in candidates:
        p = os.path.join(base_dir, "deps", name)
        if os.path.exists(p):
            return p

    # Root directory (development mode)
    for name in candidates:
        p = os.path.join(base_dir, name)
        if os.path.exists(p):
            return p

    return None


def _same_library_path(first: str, second: str) -> bool:
    """Return whether two paths resolve to the same shared library."""
    normalized_first = os.path.normcase(os.path.realpath(os.path.abspath(first)))
    normalized_second = os.path.normcase(os.path.realpath(os.path.abspath(second)))
    return normalized_first == normalized_second


def _wheel_lib_path() -> str | None:
    """Return the native library path only for the installed wheel layout."""
    package_lib_dir = os.path.join(os.path.dirname(__file__), "lib")
    for name in _platform_lib_names():
        path = os.path.join(package_lib_dir, name)
        if os.path.isfile(path):
            return path
    return None


_REINSTALL_PINNED_OVSTAGE = "Reinstall the pinned ovstage."


def _wheel_ovstage_requirement():
    """Return this distribution's applicable ovstage requirement, if it declares one.

    A source tree with no installed ovphysx metadata, and a requirement line that
    does not apply to this environment, both return None so loading continues.
    """
    try:
        declared = importlib.metadata.requires("ovphysx")
    except importlib.metadata.PackageNotFoundError:
        return None
    if not declared:
        return None

    # Imported here so a metadata-less source tree can load without packaging.
    from packaging.requirements import InvalidRequirement, Requirement

    for raw in declared:
        try:
            requirement = Requirement(raw)
        except InvalidRequirement:
            continue
        if requirement.name != "ovstage":
            continue
        if requirement.marker is not None and not requirement.marker.evaluate():
            continue
        return requirement
    return None


def _ovstage_pin_error() -> OSError | None:
    """Return a pin error when the installed ovstage cannot satisfy the wheel.

    The caller raises it before preload and before dlopen. A satisfied pin, or
    no declared pin, returns None.
    """
    requirement = _wheel_ovstage_requirement()
    if requirement is None:
        return None
    try:
        installed = importlib.metadata.version("ovstage")
    except importlib.metadata.PackageNotFoundError:
        return OSError(
            "ovstage is not installed. "
            f"This ovphysx package requires {requirement}. {_REINSTALL_PINNED_OVSTAGE}"
        )

    from packaging.version import InvalidVersion

    try:
        satisfies = bool(requirement.specifier.contains(installed))
    except InvalidVersion:
        satisfies = False
    if satisfies:
        return None
    return OSError(
        f"ovstage {installed} does not satisfy this ovphysx package's requirement {requirement}. "
        f"{_REINSTALL_PINNED_OVSTAGE}"
    )


def _load_failure(bundled_error: OSError | None, errors: list[str]) -> OSError:
    """Build the final load error, keeping a bundled failure the caller can see."""
    parts: list[str] = []
    if bundled_error is not None:
        parts.append(f"Bundled load failed: {bundled_error}")
    if errors:
        parts.append("Load attempts:\n  - " + "\n  - ".join(errors))
    detail = ("\n" + "\n".join(parts)) if parts else ""
    names_ovstage = bundled_error is not None and "ovstage" in str(bundled_error).casefold()
    if names_ovstage:
        message = (
            "Could not load libovphysx because the bundled library failed to load ovstage. "
            f"{_REINSTALL_PINNED_OVSTAGE}{detail}"
        )
    else:
        message = (
            "Could not load libovphysx (bundled or system). Consider installing a wheel that includes the "
            "native library for your platform, or set OVPHYSX_LIB to the shared library path."
            f"{detail}"
        )
    return OSError(message)


def _load_library() -> ctypes.CDLL:
    """Load libovphysx shared library.

    Order:
    - OVPHYSX_LIB (absolute path) - takes precedence for development mode
    - Packaged/bundled binary inside this wheel (platform-specific name)
    - Default linker paths: platform name
    """
    # On Windows, register the dependency directories so that ovphysx.dll's
    # transitive runtime dependencies in lib/ and plugins/ resolve without
    # __init__.py's bootstrap having run first. On Linux, rpath=$ORIGIN covers
    # this wheel's own plugins. The cross-wheel ovstage library is preloaded by
    # _preload_ovstage_runtime_deps() below.
    lib_env = os.environ.get("OVPHYSX_LIB")
    bundled = _bundled_lib_path()
    wheel_lib = _wheel_lib_path()
    uses_bundled_lib = not lib_env or (wheel_lib is not None and _same_library_path(lib_env, wheel_lib))
    if uses_bundled_lib:
        # Refuse a known-bad companion before mapping libovstage or libovphysx.
        # An external OVPHYSX_LIB is an SDK runtime and is not held to this pin.
        pin_error = _ovstage_pin_error()
        if pin_error is not None:
            raise pin_error
    if lib_env and not uses_bundled_lib:
        # OVPHYSX_LIB selects a complete SDK runtime, not just libovphysx.
        # Keep later ovstage Python loads on that same module directory.
        _prefer_ovstage_runtime_dir(os.path.dirname(os.path.abspath(lib_env)))

    if sys.platform == "win32":
        _preload_windows_cpp_runtime()
        pkg_dir = os.path.dirname(__file__)
        ovstage_bin_dir = _ovstage_bin_dir(pkg_dir)
        try:
            if lib_env and not uses_bundled_lib:
                # Derive SDK root from OVPHYSX_LIB (<root>/bin/ovphysx.dll on Windows,
                # <root>/lib/libovphysx.so on Linux). In SDK install mode the DLL
                # imports dependencies from sibling plugin directories before
                # Python has loaded ovphysx.
                sdk_root = os.path.dirname(os.path.dirname(lib_env))
                _add_dll_directory(os.path.join(sdk_root, "bin"))
                _add_dll_directory(os.path.join(sdk_root, "plugins"))
                _add_dll_directory(os.path.join(sdk_root, "plugins", "bin", "deps"))
            else:
                _add_dll_directory(os.path.join(pkg_dir, "lib"))
                _add_dll_directory(os.path.join(pkg_dir, "plugins"))

            # Neither the SDK nor this wheel ships ovstage, and ovphysx.dll imports
            # it. os.add_dll_directory() does not search subdirectories, so
            # ovstage's own dependency closure under plugins/ needs its own entry.
            _add_dll_directory(ovstage_bin_dir)
            _add_dll_directory(os.path.join(ovstage_bin_dir, "plugins"))
            _prefer_ovstage_runtime_dir(ovstage_bin_dir)
        except Exception as e:
            _logger.debug("Failed to add DLL directories to search path: %s", e)

    if uses_bundled_lib:
        # An override that resolves to this wheel's own library still needs the
        # exact sibling ovstage wheel dependency closure.
        _preload_ovstage_runtime_deps()

    # Check OVPHYSX_LIB first (development mode takes precedence over bundled deps)
    env_override = lib_env
    if env_override:
        _logger.info("Loading library from OVPHYSX_LIB=%s (overriding bundled/default discovery)", env_override)
        try:
            return _NativeLibrary(env_override)
        except OSError as e:
            raise OSError(f"Failed to load OVPHYSX_LIB='{env_override}': {e}") from e

    # Fall back to the bundled library when OVPHYSX_LIB is not set.
    bundled_error: OSError | None = None
    if bundled:
        try:
            # Keep ctypes' secure Windows defaults. They include the absolute
            # DLL's directory and the os.add_dll_directory() paths above.
            # winmode=0 would bypass those registered dependency directories.
            return _NativeLibrary(bundled)
        except OSError as e:
            bundled_error = e
            _logger.warning("Failed to load bundled library %s: %s; will try fallback paths", bundled, e)

    errors: list[str] = []

    # Default linker paths
    for name in _platform_lib_names():
        try:
            return _NativeLibrary(name)
        except OSError as e:
            errors.append(f"{name}: {e}")
            continue

    raise _load_failure(bundled_error, errors) from bundled_error


_lib = _load_library()
_logger.debug("Loaded library: %s", _lib)
# Only eager prototype declarations below require their symbols. Later optional
# probes must retain ctypes' AttributeError/hasattr behavior. Keep all optional
# hasattr/getattr probes below the _binding_required_api = False reset.
_lib._binding_required_api = True


class ovphysx_string_t(ctypes.Structure):
    """String structure with pointer and length (matches ovphysx_string_t in C API)."""

    _fields_ = [
        ("ptr", c_char_p),
        ("length", c_size_t),
    ]

    def __init__(self, value=None):
        super().__init__()
        encoded = str(value or "").encode("utf-8")
        self._bytes = ctypes.create_string_buffer(encoded)
        self.ptr = ctypes.cast(self._bytes, c_char_p)
        self.length = len(encoded)

    def __str__(self):
        # Decode by length so input views and embedded bytes remain unambiguous.
        # Output strings also guarantee ptr[length] == NUL.
        if not self.ptr or not self.length:
            return ""
        return ctypes.string_at(self.ptr, self.length).decode("utf-8")

    def __bool__(self):
        return self.ptr is not None and self.length > 0

    def __len__(self) -> int:
        """Return byte length (excluding null terminator)."""
        return int(self.length)


class ovphysx_omnipvd_destination_t(ctypes.Structure):
    """Late OmniPVD destination (matches ovphysx_omnipvd_destination_t)."""

    _fields_ = [
        ("transport", c_int),
        ("file_path", ovphysx_string_t),
        ("tcp_address", ovphysx_string_t),
        ("tcp_port", c_uint32),
        ("tcp_timeout_ms", c_int32),
    ]


class ovphysx_omnipvd_recording_options_t(ctypes.Structure):
    """Fixed session policy (matches ovphysx_omnipvd_recording_options_t)."""

    _fields_ = [
        ("record_secondary_data", c_bool),
        ("scene_paths", POINTER(ovphysx_string_t)),
        ("scene_count", c_uint32),
        ("object_paths", POINTER(ovphysx_string_t)),
        ("object_count", c_uint32),
        ("wait_for_selection", c_bool),
    ]


# Config key type discriminator (matches ovphysx_config_key_type_t)
OVPHYSX_CONFIG_KEY_TYPE_BOOL = 0
OVPHYSX_CONFIG_KEY_TYPE_INT32 = 1
OVPHYSX_CONFIG_KEY_TYPE_FLOAT = 2
OVPHYSX_CONFIG_KEY_TYPE_STRING = 3
OVPHYSX_CONFIG_KEY_TYPE_CARBONITE = 4


# Key union for ovphysx_config_entry_t
class _config_key_union(ctypes.Union):
    _fields_ = [
        ("bool_key", c_int),  # ovphysx_config_bool_t enum
        ("int32_key", c_int),  # ovphysx_config_int32_t enum
        ("float_key", c_int),  # ovphysx_config_float_t enum
        ("string_key", c_int),  # ovphysx_config_string_t enum
        ("carbonite_key", ovphysx_string_t),  # for KEY_TYPE_CARBONITE
    ]


# Value union for ovphysx_config_entry_t
class _config_value_union(ctypes.Union):
    _fields_ = [
        ("bool_value", ctypes.c_bool),
        ("int32_value", c_int32),
        ("float_value", c_float),
        ("string_value", ovphysx_string_t),  # for KEY_TYPE_STRING and KEY_TYPE_CARBONITE
    ]


class ovphysx_config_entry_t(ctypes.Structure):
    """Typed config entry (matches ovphysx_config_entry_t in C API)."""

    _fields_ = [
        ("key_type", c_int),  # ovphysx_config_key_type_t enum
        ("key", _config_key_union),
        ("value", _config_value_union),
    ]


OVPHYSX_CONFIG_VALUE_BOOL = 0
OVPHYSX_CONFIG_VALUE_INT64 = 1
OVPHYSX_CONFIG_VALUE_DOUBLE = 2
OVPHYSX_CONFIG_VALUE_STRING = 3


class _scoped_config_value_union(ctypes.Union):
    _fields_ = [
        ("bool_value", ctypes.c_bool),
        ("int64_value", ctypes.c_int64),
        ("double_value", ctypes.c_double),
        ("string_value", ovphysx_string_t),
    ]


class ovphysx_config_value_t(ctypes.Structure):
    """Tagged value shared by instance and global configuration."""

    _fields_ = [
        ("type", c_int),
        ("value", _scoped_config_value_union),
    ]


# Matches ovphysx_create_args in the C API.
class ovphysx_create_args(ctypes.Structure):
    """Configuration for creating an ovphysx instance."""

    _fields_ = [
        ("bundled_deps_path", ovphysx_string_t),
        ("config_entries", POINTER(ovphysx_config_entry_t)),
        ("config_entry_count", c_uint32),
        ("active_cuda_gpus", ovphysx_string_t),
    ]


# ovphysx result structures
class ovphysx_result_t(ctypes.Structure):
    """Result returned by synchronous API functions."""

    _fields_ = [
        ("status", c_int),
    ]


class ovphysx_enqueue_result_t(ctypes.Structure):
    """Admission status and copyable task receipt returned by task producers."""

    _fields_ = [
        ("status", c_int),
        ("op_index", c_uint64),
        ("instance", c_uint64),
    ]


class ovphysx_wait_task_result_t(ctypes.Structure):
    """Owned task failures and the earliest pending receipt returned by a wait."""

    _fields_ = [
        ("error_tasks", POINTER(ovphysx_enqueue_result_t)),
        ("num_errors", c_size_t),
        ("pending_task", ovphysx_enqueue_result_t),
    ]


class ovphysx_cuda_sync_t(ctypes.Structure):
    """CUDA synchronization for GPU operations."""

    _fields_ = [
        ("stream", c_uint64),
        ("wait_event", c_uint64),
        ("signal_event", c_uint64),
    ]


class ovphysx_tensor_binding_desc_t(ctypes.Structure):
    """Descriptor for creating a tensor binding.

    A tensor binding connects physics-object paths to a tensor type, enabling
    bulk read/write for authored USD objects and runtime-only clones.

    Prim selection (mutually exclusive - use ONE of these):
      - pattern: Glob pattern like "/World/robot*"
      - prim_paths: Explicit list of exact physics-object paths

    If prim_paths is set, pattern is ignored.
    """

    _fields_ = [
        ("pattern", ovphysx_string_t),  # Physics-object path glob
        ("prim_paths", POINTER(ovphysx_string_t)),  # Exact object paths (NULL = use pattern)
        ("prim_paths_count", c_uint32),  # Number of object paths (0 = use pattern)
        ("tensor_type", c_int),  # ovphysx_tensor_type_t enum
    ]


class ovphysx_query_selection_t(ctypes.Structure):
    """Prim-set selection for ovphysx_query_selection (matches ovphysx_query_selection_t in C API).

    An explicit list of native ovx_primpath_t handles OR a glob pattern, applied to BOTH the read and a
    write opened over the query (ADR-0025). A selected query has no scope: it covers every selected object
    of its type, sleeping ones included. prim_paths wins over pattern when both are set; they are never
    combined. prim_paths are interned prim-path handles the
    caller already holds (a read group's ``prim_list`` or ``ovstage.PathDictionary.intern_path``), NOT
    strings; pattern stays a glob string.
    """

    _fields_ = [
        ("pattern", ovphysx_string_t),  # Physics-object path glob (ignored if prim_paths is set)
        ("prim_paths", POINTER(c_uint64)),  # Native ovx_primpath_t handles (NULL = use pattern)
        ("prim_paths_count", c_uint32),  # Number of handles (0 = use pattern)
    ]


class ovphysx_tensor_spec_t(ctypes.Structure):
    """Tensor dtype, rank, and shape for DLTensor construction.

    Use ovphysx_get_tensor_binding_spec() to get the exact dtype, rank, and shape
    needed to allocate a layout-compatible tensor. Use
    ovphysx_get_tensor_binding_native_device() to query native memory residency.

    Tensor specifications by type:
      - Rigid body pose:     ndim=2, shape=[N, 7]
      - Rigid body velocity: ndim=2, shape=[N, 6]
      - Articulation root:   ndim=2, shape=[N, 7] or [N, 6]
      - Articulation links:  ndim=3, shape=[N, L, 7] or [N, L, 6]
      - Articulation DOF:    ndim=2, shape=[N, D]
      - Deformable body:     ndim=3, shape=[N, V, C] or [N, E, K]
      - Deformable material: ndim=1, shape=[M]
    """

    _fields_ = [
        ("dtype", DLDataType),  # DLPack data type for this tensor type
        ("ndim", c_int32),  # Number of dimensions (2 or 3)
        ("shape", c_int64 * 4),  # Shape dimensions [dim0, dim1, dim2, 0]
    ]


class ovphysx_articulation_metadata_t(ctypes.Structure):
    """Articulation topology metadata (matches ovphysx_articulation_metadata_t in C API)."""

    _fields_ = [
        ("dof_count", c_int32),
        ("body_count", c_int32),
        ("joint_count", c_int32),
        ("fixed_tendon_count", c_int32),
        ("spatial_tendon_count", c_int32),
        ("is_fixed_base", ctypes.c_bool),
    ]


# --- ovstage / ovx native types (the read surface uses these directly) ---------
# These ctypes structs mirror the C ABI layout of ovstage's own types from
# <ovstage/ovstage_api/ovstage_api_types.h> and <ovx/string_types.h>. Field
# order, types and padding must match those headers exactly.


class ovx_string_t(ctypes.Structure):
    """ovx_string_t: pointer + length (not necessarily null-terminated)."""

    _fields_ = [
        ("ptr", c_char_p),
        ("length", c_size_t),
    ]


OVX_INVALID_TOKEN = 0xFFFFFFFFFFFFFFFF  # ovstage's <ovx/types.h>; token 0 is the empty string


class ovx_token_or_string_t(ctypes.Structure):
    """ovx_token_or_string_t: an interned ``token`` OR a ``string`` name.

    A non-NULL ``string.ptr`` selects the string and ignores ``token``. Otherwise ``token``
    names the attribute: 0 is the empty string and 2**64 - 1 (OVX_INVALID_TOKEN) is invalid.
    """

    _fields_ = [
        ("token", c_uint64),  # ovx_token_t
        ("string", ovx_string_t),
    ]


class ovstage_ordinal_range_t(ctypes.Structure):
    """ovstage_ordinal_range_t: range for update_from_ovstage.

    ``has_start_ordinal`` True selects the closed range [start_ordinal, end_ordinal].
    False selects the single end_ordinal.
    """

    _fields_ = [
        ("start_ordinal", c_int64),  # ovstage_ordinal_t (int64_t)
        ("end_ordinal", c_int64),
        ("has_start_ordinal", ctypes.c_bool),
    ]


class ovstage_prim_group_t(ctypes.Structure):
    """ovstage_prim_group_t: which prims a group covers."""

    _fields_ = [
        ("list", c_uint64),  # ovx_primpath_list_t
        ("offset", c_uint32),
        ("count", c_uint32),
        ("index_map", POINTER(c_uint32)),
    ]


class ovstage_cuda_sync_t(ctypes.Structure):
    """ovstage_cuda_sync_t - producer stream and wait event."""

    _fields_ = [
        ("stream", c_size_t),
        ("wait_event", c_size_t),
    ]


class ovstage_data_t(ctypes.Structure):
    """ovstage_data_t: borrowed tensor(s) plus sparsity / GPU-sync metadata."""

    _fields_ = [
        ("tensors", POINTER(DLTensor)),
        ("tensor_count", c_uint32),
        ("count", c_uint32),
        ("index_map", POINTER(c_uint32)),
        ("mask", c_void_p),  # ovstage_mask_t (const uint64_t*)
        ("cuda_sync", ovstage_cuda_sync_t),
    ]


class ovstage_attribute_meta_t(ctypes.Structure):
    """ovstage_attribute_meta_t: write floor + layout generation."""

    _fields_ = [
        ("attribute_write_floor_ordinal", c_int64),  # ovstage_ordinal_t (int64_t)
        ("layout_generation", c_uint64),
    ]


class ovstage_read_column_t(ctypes.Structure):
    """ovstage_read_column_t: one attribute column of a read group (ovstage's own type).

    ``attribute`` is an interned token (resolve through the owning attached Stage
    dictionary). ``data.tensors`` is a borrowed array of ``data.tensor_count`` DLTensors
    with tuple width in each tensor's ``dtype.lanes``. Field order/types/padding must
    match ovstage_api_types.h exactly.
    """

    _fields_ = [
        ("attribute", c_uint64),  # ovx_token_t
        ("ordinal", c_int64),  # ovstage_ordinal_t (int64_t)
        ("is_delete", ctypes.c_bool),
        ("is_array", ctypes.c_bool),
        ("semantic", c_int32),  # ovstage_attribute_semantic_t
        ("data", ovstage_data_t),
        ("meta", ovstage_attribute_meta_t),
    ]


class ovstage_read_group_t(ctypes.Structure):
    """ovstage_read_group_t: one physics-output column group (ovstage's own type).

    The ovphysx output read returns these verbatim (producer-owned borrowed pointer
    from :func:`ovphysx_fetch_read_next`). Each carries one attribute column,
    ``columns[0]`` (``column_count == 1``). ``prims.list`` is an interned handle (resolve
    through the owning attached Stage dictionary). The group struct and ``prims.list`` stay
    valid until ``read_group_id`` is released. The column, numeric tensor, prim-index-map,
    data-index-map, mask, and event storage stays valid until the enclosing read session is
    released. Field order/types/padding must match ovstage_api_types.h exactly.
    """

    _fields_ = [
        ("read_group_id", c_uint64),  # ovstage_read_group_id_t
        ("prims", ovstage_prim_group_t),
        ("columns", POINTER(ovstage_read_column_t)),  # const ovstage_read_column_t*
        ("column_count", c_size_t),
    ]


class ovstage_map_group_t(ctypes.Structure):
    """ovstage_map_group_t: one WRITABLE group from the app -> physics write (ADR-0012).

    The writable twin of :class:`ovstage_read_column_t` with its group's prims, minus the
    fields a write cannot carry: no ``read_group_id`` (a committed group is identified by its
    ADDRESS, which is why the pointer from :func:`ovphysx_fetch_write_next` must be passed
    back to :func:`ovphysx_commit_group` unchanged), and no ``attribute``. The enclosing fetched-write result supplies the original
    attribute request index.

    ``data.tensors`` is a borrowed array of ``data.tensor_count`` DLTensors pointing at
    storage the CALLER fills. Valid until the write session is released. Field
    order/types/padding must match ovstage_api_types.h exactly.
    """

    _fields_ = [
        ("prims", ovstage_prim_group_t),
        ("data", ovstage_data_t),
        ("meta", ovstage_attribute_meta_t),
    ]


class ovstage_query_result_t(ctypes.Structure):
    """ovstage_query_result_t: query discovery summary (ovstage's own type).

    ``attributes`` is a borrowed array of ``attribute_count`` interned attribute
    tokens, valid until the query is released. ``total_prim_count == 0`` is the
    empty-match case.
    """

    _fields_ = [
        ("query_result_id", c_uint64),  # ovstage_query_result_id_t
        ("attributes", POINTER(c_uint64)),  # const ovx_token_t*
        ("attribute_count", c_size_t),
        ("all_handle", c_uint64),  # ovstage_query_handle_t
        ("total_prim_count", c_size_t),
    ]


class ovphysx_read_attribute_result_t(ctypes.Structure):
    _fields_ = [("attribute", c_uint64), ("group_count", c_size_t), ("omission_reasons", c_uint32)]


class ovphysx_read_result_t(ctypes.Structure):
    _fields_ = [("total_prim_count", c_size_t), ("attribute_count", c_size_t),
                ("attributes", POINTER(ovphysx_read_attribute_result_t))]


class ovphysx_write_attribute_result_t(ctypes.Structure):
    _fields_ = [("attribute", c_uint64), ("group_count", c_size_t)]


class ovphysx_write_result_t(ctypes.Structure):
    _fields_ = [("total_prim_count", c_size_t), ("attribute_count", c_size_t),
                ("attributes", POINTER(ovphysx_write_attribute_result_t))]


class ovphysx_fetched_write_group_t(ctypes.Structure):
    _fields_ = [("group", POINTER(ovstage_map_group_t)), ("attribute_index", c_size_t)]


# Core API function prototypes
_lib.ovphysx_initialize.restype = ovphysx_result_t
_lib.ovphysx_initialize.argtypes = []

_lib.ovphysx_shutdown.restype = ovphysx_result_t
_lib.ovphysx_shutdown.argtypes = []

_lib.ovphysx_create_instance.restype = ovphysx_result_t
_lib.ovphysx_create_instance.argtypes = [POINTER(c_uint64)]

_lib.ovphysx_create_instance_with_args.restype = ovphysx_result_t
_lib.ovphysx_create_instance_with_args.argtypes = [POINTER(ovphysx_create_args), POINTER(c_uint64)]

_lib.ovphysx_destroy_instance.restype = ovphysx_result_t
_lib.ovphysx_destroy_instance.argtypes = [c_uint64]

# The pre-release start signature now includes options. Require its layout
# export so an older two-argument library cannot silently ignore the selection.
_lib.ovphysx_internal_omnipvd_recording_options_sizeof.argtypes = []
_lib.ovphysx_internal_omnipvd_recording_options_sizeof.restype = c_size_t
if _lib.ovphysx_internal_omnipvd_recording_options_sizeof() != ctypes.sizeof(ovphysx_omnipvd_recording_options_t):
    raise RuntimeError("OmniPVD recording options ABI mismatch; set OVPHYSX_LIB to the matching library")

# wait_for_selection can occupy old tail padding, so size alone is insufficient.
_lib.ovphysx_internal_omnipvd_recording_options_offset.argtypes = [c_int]
_lib.ovphysx_internal_omnipvd_recording_options_offset.restype = c_size_t
if (_lib.ovphysx_internal_omnipvd_recording_options_offset(5) !=
        ovphysx_omnipvd_recording_options_t.wait_for_selection.offset):
    raise RuntimeError("OmniPVD recording options ABI mismatch; set OVPHYSX_LIB to the matching library")

_lib.ovphysx_ovd_start_recording.argtypes = [
    c_uint64, POINTER(ovphysx_omnipvd_destination_t), POINTER(ovphysx_omnipvd_recording_options_t)
]
_lib.ovphysx_ovd_start_recording.restype = ovphysx_result_t

_lib.ovphysx_ovd_stop_recording.restype = ovphysx_result_t
_lib.ovphysx_ovd_stop_recording.argtypes = [c_uint64]

_lib.ovphysx_ovd_is_recording.restype = ovphysx_result_t
_lib.ovphysx_ovd_is_recording.argtypes = [c_uint64, POINTER(ctypes.c_bool)]

_lib.ovphysx_step.restype = ovphysx_enqueue_result_t
_lib.ovphysx_step.argtypes = [c_uint64, c_float]

_lib.ovphysx_step_sync.restype = ovphysx_result_t
_lib.ovphysx_step_sync.argtypes = [c_uint64, c_float]

_lib.ovphysx_update_articulations_kinematic.restype = ovphysx_enqueue_result_t
_lib.ovphysx_update_articulations_kinematic.argtypes = [c_uint64, c_uint64, c_uint32, ovstage_cuda_sync_t]

_lib.ovphysx_evaluate_sdf_shapes.restype = ovphysx_enqueue_result_t
_lib.ovphysx_evaluate_sdf_shapes.argtypes = [c_uint64, c_uint64, c_void_p, c_void_p, ovstage_cuda_sync_t]

# Returns a const ovstage_population_desc_t*; ovphysx.population.physics_population_desc() is the Python form.
_lib.ovphysx_get_physics_population_desc.restype = c_void_p
_lib.ovphysx_get_physics_population_desc.argtypes = []

_lib.ovphysx_attach_ovstage.restype = ovphysx_enqueue_result_t
# stage is an opaque ovstage_instance_t*, passed as c_void_p.
_lib.ovphysx_attach_ovstage.argtypes = [c_uint64, ctypes.c_void_p, c_int64]

_lib.ovphysx_update_from_ovstage.restype = ovphysx_enqueue_result_t
_lib.ovphysx_update_from_ovstage.argtypes = [c_uint64, ovstage_ordinal_range_t]

class ovphysx_contact_sensor_selection_t(ctypes.Structure):
    """One contact-sensor selection and its filters for ovphysx_query_contacts (matches the C struct, ADR-0044)."""

    _fields_ = [
        ("sensors", ovphysx_query_selection_t),  # The sensor bodies
        ("filters", POINTER(ovphysx_query_selection_t)),  # filters_per_sensor filter selections, or NULL
    ]


# Physics output read (ADR-0007), using ovstage-native types.
_lib.ovphysx_query.restype = ovphysx_enqueue_result_t
_lib.ovphysx_query.argtypes = [c_uint64, c_int32, c_int32, POINTER(c_uint64), POINTER(ovstage_query_result_t)]

_lib.ovphysx_query_selection.restype = ovphysx_enqueue_result_t
_lib.ovphysx_query_selection.argtypes = [
    c_uint64, c_int32, POINTER(ovphysx_query_selection_t), POINTER(c_uint64), POINTER(ovstage_query_result_t)]

_lib.ovphysx_query_contacts.restype = ovphysx_enqueue_result_t
_lib.ovphysx_query_contacts.argtypes = [
    c_uint64, POINTER(ovphysx_contact_sensor_selection_t), c_uint32, c_uint32,
    POINTER(c_uint64), POINTER(ovstage_query_result_t)]

# attributes are ovx_token_or_string_t (string name or interned token per entry).
_lib.ovphysx_read.restype = ovphysx_enqueue_result_t
_lib.ovphysx_read.argtypes = [c_uint64, c_uint64, POINTER(ovx_token_or_string_t), c_size_t, ovstage_cuda_sync_t,
                              POINTER(c_uint64), POINTER(ovphysx_read_result_t)]

# Producer-owned group: fetch returns a borrowed ovstage_read_group_t* (POINTER(POINTER(...))).
_lib.ovphysx_fetch_read_next.restype = ovphysx_enqueue_result_t
_lib.ovphysx_fetch_read_next.argtypes = [c_uint64, c_uint64, POINTER(POINTER(ovstage_read_group_t))]

# App -> physics write: attributes retain their original request indices.
_lib.ovphysx_write.restype = ovphysx_enqueue_result_t
_lib.ovphysx_write.argtypes = [c_uint64, c_uint64, POINTER(ovx_token_or_string_t), c_size_t, POINTER(c_uint64), POINTER(ovphysx_write_result_t)]

# Producer-owned group, and the pointer IS the commit identity: hand it back verbatim.
_lib.ovphysx_fetch_write_next.restype = ovphysx_enqueue_result_t
_lib.ovphysx_fetch_write_next.argtypes = [c_uint64, c_uint64, POINTER(ovphysx_fetched_write_group_t)]

_lib.ovphysx_commit_group.restype = ovphysx_enqueue_result_t
_lib.ovphysx_commit_group.argtypes = [c_uint64, c_uint64, POINTER(ovstage_map_group_t), ovstage_cuda_sync_t]

_lib.ovphysx_commit_group_masked.restype = ovphysx_enqueue_result_t
# row_mask is a DLTensor*, passed as c_void_p.
_lib.ovphysx_commit_group_masked.argtypes = [c_uint64, c_uint64, POINTER(ovstage_map_group_t), c_void_p,
                                             ovstage_cuda_sync_t]

_lib.ovphysx_release_write.restype = ovphysx_enqueue_result_t
_lib.ovphysx_release_write.argtypes = [c_uint64, c_uint64]

# (object type, attribute) writability classification (REQ-INPUT-COVERAGE-001 AC-2). Global, not
# per-instance: writability is a property of the write API, not of any live scene.
_lib.ovphysx_writability.restype = ovphysx_result_t
_lib.ovphysx_writability.argtypes = [c_int32, POINTER(ovx_token_or_string_t), POINTER(c_int32)]

_lib.ovphysx_release_group.restype = ovphysx_enqueue_result_t
_lib.ovphysx_release_group.argtypes = [c_uint64, c_uint64, c_uint64]

_lib.ovphysx_release_read.restype = ovphysx_enqueue_result_t
_lib.ovphysx_release_read.argtypes = [c_uint64, c_uint64]

_lib.ovphysx_release_query.restype = ovphysx_enqueue_result_t
_lib.ovphysx_release_query.argtypes = [c_uint64, c_uint64]

_lib.ovphysx_detach_ovstage.restype = ovphysx_enqueue_result_t
_lib.ovphysx_detach_ovstage.argtypes = [c_uint64]

_lib.ovphysx_is_stage_attached.restype = ovphysx_result_t
_lib.ovphysx_is_stage_attached.argtypes = [c_uint64, c_void_p, POINTER(ctypes.c_bool)]

# Private checked CUDA wait for the Python read handoff; not a public C API.
_lib.ovphysx_internal_cuda_stream_wait_event.restype = ovphysx_result_t
_lib.ovphysx_internal_cuda_stream_wait_event.argtypes = [c_void_p, c_void_p]

# Private session ownership check; not part of the public C API.
_lib.ovphysx_internal_get_attach_handle.restype = ovphysx_result_t
_lib.ovphysx_internal_get_attach_handle.argtypes = [c_uint64, POINTER(c_uint64)]

# Private output-cache validity check; never exposes the borrowed dictionary.
_lib.ovphysx_internal_is_query_valid.restype = ovphysx_result_t
_lib.ovphysx_internal_is_query_valid.argtypes = [c_uint64, c_uint64, POINTER(ctypes.c_bool)]

_lib.ovphysx_clone.restype = ovphysx_enqueue_result_t
_lib.ovphysx_clone.argtypes = [
    c_uint64,
    ovphysx_string_t,
    POINTER(ovphysx_string_t),
    c_uint32,
    POINTER(c_float),
    POINTER(c_uint32),
]

# Scoped config API
_lib.ovphysx_set_global_config.restype = ovphysx_result_t
_lib.ovphysx_set_global_config.argtypes = [c_int, ovphysx_config_value_t]

_lib.ovphysx_get_global_config.restype = ovphysx_result_t
_lib.ovphysx_get_global_config.argtypes = [c_int, POINTER(ovphysx_config_value_t)]

_lib.ovphysx_set_config.restype = ovphysx_result_t
_lib.ovphysx_set_config.argtypes = [c_uint64, c_int, ovphysx_config_value_t]

_lib.ovphysx_get_config.restype = ovphysx_result_t
_lib.ovphysx_get_config.argtypes = [c_uint64, c_int, POINTER(ovphysx_config_value_t)]

# Legacy typed config API
_lib.ovphysx_set_global_config_entry.restype = ovphysx_result_t
_lib.ovphysx_set_global_config_entry.argtypes = [ovphysx_config_entry_t]

_lib.ovphysx_get_global_config_bool.restype = ovphysx_result_t
_lib.ovphysx_get_global_config_bool.argtypes = [c_int, POINTER(ctypes.c_bool)]

_lib.ovphysx_get_global_config_int32.restype = ovphysx_result_t
_lib.ovphysx_get_global_config_int32.argtypes = [c_int, POINTER(c_int32)]

_lib.ovphysx_get_global_config_float.restype = ovphysx_result_t
_lib.ovphysx_get_global_config_float.argtypes = [c_int, POINTER(c_float)]

_lib.ovphysx_get_global_config_string.restype = ovphysx_result_t
_lib.ovphysx_get_global_config_string.argtypes = [c_int, POINTER(ovphysx_string_t), POINTER(c_size_t)]

# Async operations
_lib.ovphysx_wait_task.restype = ovphysx_result_t
_lib.ovphysx_wait_task.argtypes = [c_uint64, ovphysx_enqueue_result_t, c_uint64, POINTER(ovphysx_wait_task_result_t)]

_lib.ovphysx_wait_all.restype = ovphysx_result_t
_lib.ovphysx_wait_all.argtypes = [c_uint64, c_uint64, POINTER(ovphysx_wait_task_result_t)]

_lib.ovphysx_query_task_status.restype = ovphysx_result_t
_lib.ovphysx_query_task_status.argtypes = [c_uint64, ovphysx_enqueue_result_t, POINTER(c_int)]

_lib.ovphysx_get_last_error.restype = ovphysx_string_t
_lib.ovphysx_get_last_error.argtypes = []

_lib.ovphysx_get_last_task_error.restype = ovphysx_string_t
_lib.ovphysx_get_last_task_error.argtypes = [c_uint64, ovphysx_enqueue_result_t]

_lib.ovphysx_destroy_wait_task_result.restype = None
_lib.ovphysx_destroy_wait_task_result.argtypes = [POINTER(ovphysx_wait_task_result_t)]

ovphysx_object_created_fn = ctypes.CFUNCTYPE(None, ovphysx_string_t, c_int32, c_void_p)
ovphysx_object_destroyed_fn = ovphysx_object_created_fn
ovphysx_all_objects_destroyed_fn = ctypes.CFUNCTYPE(None, c_void_p)


class ovphysx_object_change_callbacks_t(ctypes.Structure):
    _fields_ = [
        ("on_object_created", ovphysx_object_created_fn),
        ("on_object_destroyed", ovphysx_object_destroyed_fn),
        ("on_all_objects_destroyed", ovphysx_all_objects_destroyed_fn),
        ("user_data", c_void_p),
    ]


_lib.ovphysx_subscribe_object_changes.restype = ovphysx_result_t
_lib.ovphysx_subscribe_object_changes.argtypes = [
    c_uint64,
    POINTER(ovphysx_object_change_callbacks_t),
    POINTER(c_uint64),
]

_lib.ovphysx_unsubscribe_object_changes.restype = ovphysx_result_t
_lib.ovphysx_unsubscribe_object_changes.argtypes = [c_uint64, c_uint64]

# Version query
_lib.ovphysx_get_version_string.restype = c_char_p
_lib.ovphysx_get_version_string.argtypes = []

# Logging configuration API
# ovphysx_log_callback_t:
# void (*)(level, message, channel, timestamp_seconds_since_epoch, user_data)
ovphysx_log_callback_t = ctypes.CFUNCTYPE(None, c_int, ovphysx_string_t, ovphysx_string_t, ctypes.c_double, c_void_p)

_lib.ovphysx_set_log_level.restype = ovphysx_result_t
_lib.ovphysx_set_log_level.argtypes = [c_uint32]

_lib.ovphysx_get_log_level.restype = c_uint32
_lib.ovphysx_get_log_level.argtypes = []

_lib.ovphysx_enable_default_log_output.restype = ovphysx_result_t
_lib.ovphysx_enable_default_log_output.argtypes = [ctypes.c_bool]

_lib.ovphysx_set_log_callback.restype = ovphysx_result_t
_lib.ovphysx_set_log_callback.argtypes = [
    c_int,
    POINTER(ovphysx_string_t),
    c_void_p,
    c_void_p,
]

_lib.ovphysx_flush_log.restype = ovphysx_result_t
_lib.ovphysx_flush_log.argtypes = [c_uint64]

# Log diagnostics (for testing)
_lib.ovphysx_log_emit_test_messages.restype = None
_lib.ovphysx_log_emit_test_messages.argtypes = []
_lib.ovphysx_log_set_global_enabled_for_test.restype = None
_lib.ovphysx_log_set_global_enabled_for_test.argtypes = [ctypes.c_bool]
_lib.ovphysx_log_get_global_enabled_for_test.restype = ctypes.c_bool
_lib.ovphysx_log_get_global_enabled_for_test.argtypes = []

# Tensor Binding API - bulk data access for physics simulation
_lib.ovphysx_create_tensor_binding.restype = ovphysx_result_t
_lib.ovphysx_create_tensor_binding.argtypes = [
    c_uint64,  # handle
    POINTER(ovphysx_tensor_binding_desc_t),  # desc
    POINTER(c_uint64),  # out_binding_handle
]

_lib.ovphysx_destroy_tensor_binding.restype = ovphysx_result_t
_lib.ovphysx_destroy_tensor_binding.argtypes = [c_uint64, c_uint64]  # handle, binding_handle

_lib.ovphysx_get_tensor_binding_spec.restype = ovphysx_result_t
_lib.ovphysx_get_tensor_binding_spec.argtypes = [
    c_uint64,  # handle
    c_uint64,  # binding_handle
    POINTER(ovphysx_tensor_spec_t),  # out_spec
]

_lib.ovphysx_get_tensor_binding_native_device.restype = ovphysx_result_t
_lib.ovphysx_get_tensor_binding_native_device.argtypes = [
    c_uint64,  # handle
    c_uint64,  # binding_handle
    POINTER(DLDevice),  # out_device
]

_lib.ovphysx_read_tensor_binding.restype = ovphysx_result_t
_lib.ovphysx_read_tensor_binding.argtypes = [
    c_uint64,  # handle
    c_uint64,  # binding_handle
    POINTER(DLTensor),  # dst_tensor
]

_lib.ovphysx_write_tensor_binding.restype = ovphysx_result_t
_lib.ovphysx_write_tensor_binding.argtypes = [
    c_uint64,  # handle
    c_uint64,  # binding_handle
    POINTER(DLTensor),  # src_tensor
    POINTER(DLTensor),  # index_tensor (optional, can be NULL)
]

_lib.ovphysx_write_tensor_binding_masked.restype = ovphysx_result_t
_lib.ovphysx_write_tensor_binding_masked.argtypes = [
    c_uint64,  # handle
    c_uint64,  # binding_handle
    POINTER(DLTensor),  # src_tensor
    POINTER(DLTensor),  # mask_tensor
]

_lib.ovphysx_warmup.restype = ovphysx_result_t
_lib.ovphysx_warmup.argtypes = [c_uint64]  # handle

_lib.ovphysx_rigid_body_view_wake_up.restype = ovphysx_result_t
_lib.ovphysx_rigid_body_view_wake_up.argtypes = [
    c_uint64,  # handle
    c_uint64,  # binding_handle
    POINTER(DLTensor),  # indices (optional, can be NULL)
]

_lib.ovphysx_rigid_body_view_sleep.restype = ovphysx_result_t
_lib.ovphysx_rigid_body_view_sleep.argtypes = [
    c_uint64,  # handle
    c_uint64,  # binding_handle
    POINTER(DLTensor),  # indices (optional, can be NULL)
]

_lib.ovphysx_shutdown.restype = ovphysx_result_t
_lib.ovphysx_shutdown.argtypes = []

# Articulation metadata (single consolidated call)
_lib.ovphysx_get_articulation_metadata.restype = ovphysx_result_t
_lib.ovphysx_get_articulation_metadata.argtypes = [c_uint64, c_uint64, POINTER(ovphysx_articulation_metadata_t)]

_lib.ovphysx_articulation_get_dof_names.restype = ovphysx_result_t
_lib.ovphysx_articulation_get_dof_names.argtypes = [
    c_uint64,
    c_uint64,
    POINTER(ovphysx_string_t),
    c_uint32,
    POINTER(c_uint32),
]

_lib.ovphysx_articulation_get_body_names.restype = ovphysx_result_t
_lib.ovphysx_articulation_get_body_names.argtypes = [
    c_uint64,
    c_uint64,
    POINTER(ovphysx_string_t),
    c_uint32,
    POINTER(c_uint32),
]

_lib.ovphysx_articulation_get_joint_names.restype = ovphysx_result_t
_lib.ovphysx_articulation_get_joint_names.argtypes = [
    c_uint64,
    c_uint64,
    POINTER(ovphysx_string_t),
    c_uint32,
    POINTER(c_uint32),
]

_lib.ovphysx_tensor_binding_get_prim_paths.restype = ovphysx_result_t
_lib.ovphysx_tensor_binding_get_prim_paths.argtypes = [
    c_uint64,
    c_uint64,
    POINTER(ovphysx_string_t),
    c_uint32,
    POINTER(c_uint32),
]

# Contact binding API
_lib.ovphysx_create_contact_binding.restype = ovphysx_result_t
_lib.ovphysx_create_contact_binding.argtypes = [
    c_uint64,
    POINTER(ovphysx_string_t),
    c_uint32,
    POINTER(ovphysx_string_t),
    c_uint32,
    c_uint32,
    POINTER(c_uint64),
]

_lib.ovphysx_destroy_contact_binding.restype = ovphysx_result_t
_lib.ovphysx_destroy_contact_binding.argtypes = [c_uint64, c_uint64]

_lib.ovphysx_get_contact_binding_spec.restype = ovphysx_result_t
_lib.ovphysx_get_contact_binding_spec.argtypes = [c_uint64, c_uint64, POINTER(c_int32), POINTER(c_int32)]

_lib.ovphysx_contact_binding_get_sensor_paths.restype = ovphysx_result_t
_lib.ovphysx_contact_binding_get_sensor_paths.argtypes = [
    c_uint64,
    c_uint64,
    POINTER(ovphysx_string_t),
    c_uint32,
    POINTER(c_uint32),
]

_lib.ovphysx_get_object_type.restype = ovphysx_result_t
_lib.ovphysx_get_object_type.argtypes = [
    c_uint64,
    ovphysx_string_t,
    POINTER(c_uint32),
]

_lib.ovphysx_contact_binding_get_filter_paths.restype = ovphysx_result_t
_lib.ovphysx_contact_binding_get_filter_paths.argtypes = [
    c_uint64,
    c_uint64,
    POINTER(ovphysx_string_t),
    c_uint32,
    POINTER(c_uint32),
]

_lib.ovphysx_get_contact_binding_capacity.restype = ovphysx_result_t
_lib.ovphysx_get_contact_binding_capacity.argtypes = [c_uint64, c_uint64, POINTER(c_uint32)]

_lib.ovphysx_read_contact_net_normal_forces.restype = ovphysx_result_t
_lib.ovphysx_read_contact_net_normal_forces.argtypes = [c_uint64, c_uint64, POINTER(DLTensor)]

_lib.ovphysx_read_contact_net_friction_forces.restype = ovphysx_result_t
_lib.ovphysx_read_contact_net_friction_forces.argtypes = [c_uint64, c_uint64, POINTER(DLTensor)]

_lib.ovphysx_read_contact_normal_force_matrix.restype = ovphysx_result_t
_lib.ovphysx_read_contact_normal_force_matrix.argtypes = [c_uint64, c_uint64, POINTER(DLTensor)]

_lib.ovphysx_read_contact_friction_force_matrix.restype = ovphysx_result_t
_lib.ovphysx_read_contact_friction_force_matrix.argtypes = [c_uint64, c_uint64, POINTER(DLTensor)]

_lib.ovphysx_read_contact_net_forces.restype = ovphysx_result_t
_lib.ovphysx_read_contact_net_forces.argtypes = [c_uint64, c_uint64, POINTER(DLTensor)]

_lib.ovphysx_read_contact_force_matrix.restype = ovphysx_result_t
_lib.ovphysx_read_contact_force_matrix.argtypes = [c_uint64, c_uint64, POINTER(DLTensor)]

_lib.ovphysx_read_normal_contact_data.restype = ovphysx_result_t
_lib.ovphysx_read_normal_contact_data.argtypes = [
    c_uint64,
    c_uint64,
    POINTER(DLTensor),
    POINTER(DLTensor),
    POINTER(DLTensor),
    POINTER(DLTensor),
    POINTER(DLTensor),
    POINTER(DLTensor),
    POINTER(c_uint32),
]

_lib.ovphysx_read_contact_data.restype = ovphysx_result_t
_lib.ovphysx_read_contact_data.argtypes = [
    c_uint64,
    c_uint64,
    POINTER(DLTensor),
    POINTER(DLTensor),
    POINTER(DLTensor),
    POINTER(DLTensor),
    POINTER(DLTensor),
    POINTER(DLTensor),
    POINTER(c_uint32),
]

_lib.ovphysx_read_friction_contact_data.restype = ovphysx_result_t
_lib.ovphysx_read_friction_contact_data.argtypes = [
    c_uint64,
    c_uint64,
    POINTER(DLTensor),
    POINTER(DLTensor),
    POINTER(DLTensor),
    POINTER(DLTensor),
    POINTER(c_uint32),
]

_lib.ovphysx_read_friction_data.restype = ovphysx_result_t
_lib.ovphysx_read_friction_data.argtypes = [
    c_uint64,
    c_uint64,
    POINTER(DLTensor),
    POINTER(DLTensor),
    POINTER(DLTensor),
    POINTER(DLTensor),
    POINTER(c_uint32),
]

_lib.ovphysx_read_raw_contact_data.restype = ovphysx_result_t
_lib.ovphysx_read_raw_contact_data.argtypes = [
    c_uint64,  # handle
    c_uint64,  # contact_handle
    POINTER(DLTensor),  # contact_force_tensor       [C, 1]
    POINTER(DLTensor),  # contact_point_tensor       [C, 3]
    POINTER(DLTensor),  # contact_normal_tensor      [C, 3]
    POINTER(DLTensor),  # contact_separation_tensor  [C, 1]
    POINTER(DLTensor),  # sensor_layout_tensor       [S, 2] count, start
    POINTER(DLTensor),  # actor_ids_tensor           [C, 2] uint64 sensor, other
    POINTER(c_uint32),  # out_required_contact_count
]

_lib.ovphysx_contact_binding_get_other_actor_paths_from_ids.restype = ovphysx_result_t
_lib.ovphysx_contact_binding_get_other_actor_paths_from_ids.argtypes = [
    c_uint64,  # handle
    c_uint64,  # contact_handle
    POINTER(DLTensor),  # ids_tensor [N] uint64
    POINTER(ovphysx_string_t),  # out_paths
    c_uint32,  # max_paths
    POINTER(c_uint32),  # out_count
]




# Scene query types (match ovphysx_types.h)


class _SphereGeom(ctypes.Structure):
    _fields_ = [("radius", ctypes.c_float), ("position", ctypes.c_float * 3)]


class _BoxGeom(ctypes.Structure):
    _fields_ = [
        ("half_extent", ctypes.c_float * 3),
        ("position", ctypes.c_float * 3),
        ("rotation", ctypes.c_float * 4),
    ]


class _ShapeGeom(ctypes.Structure):
    _fields_ = [("prim_path", ovphysx_string_t)]


class _GeomUnion(ctypes.Union):
    _fields_ = [("sphere", _SphereGeom), ("box", _BoxGeom), ("shape", _ShapeGeom)]


class ovphysx_scene_query_geometry_desc_t(ctypes.Structure):
    """Geometry descriptor for sweep/overlap queries (matches C API)."""

    _fields_ = [("type", c_int), ("_geom", _GeomUnion)]


class ovphysx_scene_query_hit_t(ctypes.Structure):
    """Scene query hit result (matches C API)."""

    _fields_ = [
        ("collision", c_uint64),
        ("rigid_body", c_uint64),
        ("proto_index", c_uint32),
        ("normal", ctypes.c_float * 3),
        ("position", ctypes.c_float * 3),
        ("distance", ctypes.c_float),
        ("face_index", c_uint32),
        ("material", c_uint64),
    ]


# Scene query function prototypes
_lib.ovphysx_raycast.restype = ovphysx_result_t
_lib.ovphysx_raycast.argtypes = [
    c_uint64,  # handle
    ctypes.c_float * 3,  # origin
    ctypes.c_float * 3,  # direction
    ctypes.c_float,  # distance
    ctypes.c_bool,  # both_sides
    c_int,  # mode
    POINTER(POINTER(ovphysx_scene_query_hit_t)),  # out_hits
    POINTER(c_uint32),  # out_count
]

_lib.ovphysx_sweep.restype = ovphysx_result_t
_lib.ovphysx_sweep.argtypes = [
    c_uint64,  # handle
    POINTER(ovphysx_scene_query_geometry_desc_t),  # geometry
    ctypes.c_float * 3,  # direction
    ctypes.c_float,  # distance
    ctypes.c_bool,  # both_sides
    c_int,  # mode
    POINTER(POINTER(ovphysx_scene_query_hit_t)),  # out_hits
    POINTER(c_uint32),  # out_count
]

_lib.ovphysx_overlap.restype = ovphysx_result_t
_lib.ovphysx_overlap.argtypes = [
    c_uint64,  # handle
    POINTER(ovphysx_scene_query_geometry_desc_t),  # geometry
    c_int,  # mode
    POINTER(POINTER(ovphysx_scene_query_hit_t)),  # out_hits
    POINTER(c_uint32),  # out_count
]

_lib.ovphysx_scene_query_get_paths_from_ids.restype = ovphysx_result_t
_lib.ovphysx_scene_query_get_paths_from_ids.argtypes = [
    c_uint64,  # handle
    POINTER(c_uint64),  # ids
    c_uint32,  # id_count
    POINTER(ovphysx_string_t),  # out_paths
    c_uint32,  # max_paths
    POINTER(c_uint32),  # out_count
]


# ---------------------------------------------------------------------------
# SDF view
# ---------------------------------------------------------------------------

_lib.ovphysx_create_sdf_view.restype = ovphysx_result_t
_lib.ovphysx_create_sdf_view.argtypes = [
    c_uint64,  # handle
    ovphysx_string_t,  # pattern
    c_uint32,  # max_query_points
    POINTER(c_uint64),  # out_handle
]

_lib.ovphysx_sdf_view_get_count.restype = ovphysx_result_t
_lib.ovphysx_sdf_view_get_count.argtypes = [c_uint64, c_uint64, POINTER(c_uint32)]

_lib.ovphysx_sdf_view_get_max_query_points.restype = ovphysx_result_t
_lib.ovphysx_sdf_view_get_max_query_points.argtypes = [c_uint64, c_uint64, POINTER(c_uint32)]

_lib.ovphysx_evaluate_sdf.restype = ovphysx_result_t
_lib.ovphysx_evaluate_sdf.argtypes = [
    c_uint64,  # handle
    c_uint64,  # sdf_handle
    ctypes.c_void_p,  # query_points (DLTensor*)
    ctypes.c_void_p,  # out_distances_and_gradients (DLTensor*)
]

_lib.ovphysx_destroy_sdf_view.restype = ovphysx_result_t
_lib.ovphysx_destroy_sdf_view.argtypes = [c_uint64, c_uint64]

_lib._binding_required_api = False


def writability(object_type: int, attribute: str) -> int:
    """Classification of writing `attribute` on `object_type`, as `ovphysx_writability_t`.

    @implements REQ-INPUT-COVERAGE-001
    @covers AC-2

    Keyed on the same (object type, attribute) `ovphysx_write` takes and derived from the same
    write/read tables, so a caller and the implementation cannot disagree. An attribute the object
    type does not accept comes back UNCLASSIFIED (0), which is a valid answer, not an error.
    """
    encoded = attribute.encode("utf-8")  # kept alive across the call: attr.string.ptr borrows it
    attr = ovx_token_or_string_t()
    attr.token = OVX_INVALID_TOKEN
    attr.string = ovx_string_t(encoded, len(encoded))
    out = c_int32(0)
    result = _lib.ovphysx_writability(c_int32(int(object_type)), ctypes.byref(attr), ctypes.byref(out))
    if result.status != 0:  # OVPHYSX_API_SUCCESS
        err = _lib.ovphysx_get_last_error()
        msg = ctypes.string_at(err.ptr, err.length).decode("utf-8", "replace") if err and err.ptr else "unknown error"
        raise ValueError(f"ovphysx_writability({int(object_type)}, {attribute!r}) failed: {msg}")
    return int(out.value)


def get_native_version_string() -> str:
    """Return the native library version string, or empty string if unavailable."""
    try:
        value = _lib.ovphysx_get_version_string()
        if not value:
            return ""
        if isinstance(value, bytes):
            return value.decode("utf-8", errors="replace")
        return str(value)
    except Exception:
        return ""
