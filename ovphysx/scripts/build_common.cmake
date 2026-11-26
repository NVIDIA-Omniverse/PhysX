# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

# @implements REQ-PACKAGING-BUILDNUM-001
# @covers AC-4

# Common build configuration shared by the script-mode entry points.

get_filename_component(SCRIPT_DIR "${CMAKE_CURRENT_LIST_FILE}" DIRECTORY)
get_filename_component(PROJECT_ROOT "${SCRIPT_DIR}/.." ABSOLUTE)

# Licenses for third-party source incorporated into ovphysx.
set(OVPHYSX_SOURCE_COMPONENT_LICENSES
    "${PROJECT_ROOT}/tools/internal-licenses/dlpack-LICENSE.txt"
    "${PROJECT_ROOT}/tools/internal-licenses/OpenUSD-LICENSE.txt"
    "${PROJECT_ROOT}/tools/internal-licenses/vhacd-LICENSE.txt")

# Every script-mode entry point includes this file, so the Windows CMake floor is
# enforced here for all of them (`cmake -P` never reads CMakeLists.txt).
include("${PROJECT_ROOT}/cmake/RequireCMakeVersion.cmake")
ovphysx_require_cmake_version()

include("${SCRIPT_DIR}/crossplatform_helpers.cmake")
include("${SCRIPT_DIR}/host_toolchain.cmake")

if(NOT DEFINED BUILD_TYPE)
    set(BUILD_TYPE "Release")
endif()
string(TOLOWER "${BUILD_TYPE}" BUILD_TYPE_LOWER)

if(NOT DEFINED OVPHYSX_USE_RELEASE_RUNTIME_DEPS)
    if(DEFINED ENV{OVPHYSX_USE_RELEASE_RUNTIME_DEPS} AND NOT "$ENV{OVPHYSX_USE_RELEASE_RUNTIME_DEPS}" STREQUAL "")
        set(OVPHYSX_USE_RELEASE_RUNTIME_DEPS "$ENV{OVPHYSX_USE_RELEASE_RUNTIME_DEPS}")
    else()
        set(OVPHYSX_USE_RELEASE_RUNTIME_DEPS ON)
    endif()
endif()
string(TOUPPER "${OVPHYSX_USE_RELEASE_RUNTIME_DEPS}" _OVPHYSX_RELEASE_RUNTIME_DEPS_VALUE)
if(_OVPHYSX_RELEASE_RUNTIME_DEPS_VALUE MATCHES "^(ON|TRUE|YES|1)$")
    set(OVPHYSX_USE_RELEASE_RUNTIME_DEPS ON)
    set(OVPHYSX_RUNTIME_DEPS_CONFIG "release")
elseif(_OVPHYSX_RELEASE_RUNTIME_DEPS_VALUE MATCHES "^(OFF|FALSE|NO|0)$")
    set(OVPHYSX_USE_RELEASE_RUNTIME_DEPS OFF)
    if(BUILD_TYPE_LOWER STREQUAL "debug")
        set(OVPHYSX_RUNTIME_DEPS_CONFIG "debug")
    else()
        set(OVPHYSX_RUNTIME_DEPS_CONFIG "release")
    endif()
else()
    message(FATAL_ERROR
        "OVPHYSX_USE_RELEASE_RUNTIME_DEPS must be ON or OFF; got '${OVPHYSX_USE_RELEASE_RUNTIME_DEPS}'")
endif()
if(BUILD_TYPE_LOWER STREQUAL "debug" AND NOT OVPHYSX_USE_RELEASE_RUNTIME_DEPS)
    message(FATAL_ERROR
        "True-Debug runtime dependencies are unsupported because the published "
        "OVStage package supplies a Release-only resolver/client runtime. "
        "Use -DOVPHYSX_USE_RELEASE_RUNTIME_DEPS=ON for Debug compilation.")
endif()
unset(_OVPHYSX_RELEASE_RUNTIME_DEPS_VALUE)

include("${SCRIPT_DIR}/build_directory.cmake")

# Compute a safe parallel-build job count, shared by every script that invokes
# a compile (main build and the sample-test source builds). Building the
# ovruntime/PhysX stack is RAM-bound, not core-bound. USD/PhysX/boost template
# TUs hold 1-2 GiB resident per cc1plus, so an unbounded `make -j` (e.g.
# `cmake --build --parallel` with no count) spawns enough workers to exhaust
# RAM. The count is bounded by BOTH cores and RAM.
#
# -DJOBS=N overrides. CI/containers run under a cgroup CPU quota, which is
# trusted, capped at 16 for linker OOM. Bare-metal/dev uses half the cores or
# 4 GiB of RAM budget per job, whichever is smaller.
function(ovphysx_compute_build_jobs _out_var)
    if(DEFINED JOBS AND NOT "${JOBS}" STREQUAL "")
        set(${_out_var} "${JOBS}" PARENT_SCOPE)
        return()
    endif()

    set(_jobs 0)
    set(_cgroup FALSE)
    if(EXISTS "/sys/fs/cgroup/cpu.max")
        file(READ "/sys/fs/cgroup/cpu.max" _cpu_max)
        string(STRIP "${_cpu_max}" _cpu_max)
        string(REPLACE " " ";" _parts "${_cpu_max}")
        list(GET _parts 0 _quota)
        list(GET _parts 1 _period)
        if(NOT "${_quota}" STREQUAL "max")
            math(EXPR _jobs "(${_quota} + ${_period} - 1) / ${_period}")
            if(_jobs GREATER 0)
                set(_cgroup TRUE)
            endif()
        endif()
    endif()
    if(NOT _cgroup
       AND EXISTS "/sys/fs/cgroup/cpu/cpu.cfs_quota_us"
       AND EXISTS "/sys/fs/cgroup/cpu/cpu.cfs_period_us")
        file(READ "/sys/fs/cgroup/cpu/cpu.cfs_quota_us" _quota)
        file(READ "/sys/fs/cgroup/cpu/cpu.cfs_period_us" _period)
        string(STRIP "${_quota}" _quota)
        string(STRIP "${_period}" _period)
        if(_quota GREATER 0 AND _period GREATER 0)
            math(EXPR _jobs "(${_quota} + ${_period} - 1) / ${_period}")
            if(_jobs GREATER 0)
                set(_cgroup TRUE)
            endif()
        endif()
    endif()

    if(_cgroup)
        # Also clamp by the cgroup memory limit (4 GiB/job). A high CPU quota on
        # a memory-constrained runner would otherwise pick too many jobs and OOM.
        set(_cgroup_ram_jobs 0)
        if(EXISTS "/sys/fs/cgroup/memory.max")
            file(READ "/sys/fs/cgroup/memory.max" _mem_max)
            string(STRIP "${_mem_max}" _mem_max)
            if(NOT "${_mem_max}" STREQUAL "max")
                math(EXPR _cgroup_ram_jobs "${_mem_max} / 4294967296")
            endif()
        elseif(EXISTS "/sys/fs/cgroup/memory/memory.limit_in_bytes")
            file(READ "/sys/fs/cgroup/memory/memory.limit_in_bytes" _mem_max)
            string(STRIP "${_mem_max}" _mem_max)
            if(_mem_max GREATER 0)
                math(EXPR _cgroup_ram_jobs "${_mem_max} / 4294967296")
            endif()
        endif()
        if(_cgroup_ram_jobs GREATER 0 AND _cgroup_ram_jobs LESS _jobs)
            set(_jobs ${_cgroup_ram_jobs})
        endif()
        if(_jobs GREATER 16)
            set(_jobs 16)
        endif()
        if(_jobs LESS 1)
            set(_jobs 1)
        endif()
        set(${_out_var} ${_jobs} PARENT_SCOPE)
        return()
    endif()

    # Bare-metal / dev uses min(cores/2, RAM_GiB/4).
    include(ProcessorCount)
    ProcessorCount(_ncores)
    if(_ncores LESS 1)
        set(_ncores 1)
    endif()
    math(EXPR _by_core "${_ncores} / 2")

    set(_by_ram 0)
    if(EXISTS "/proc/meminfo")
        file(STRINGS "/proc/meminfo" _memtotal_line REGEX "^MemTotal:")
        string(REGEX MATCH "[0-9]+" _mem_kb "${_memtotal_line}")
        if(_mem_kb)
            # KiB divided by 4 GiB in KiB equals RAM_GiB / 4.
            math(EXPR _by_ram "${_mem_kb} / 4194304")
        endif()
    endif()

    set(_result ${_by_core})
    if(_by_ram GREATER 0 AND _by_ram LESS _result)
        set(_result ${_by_ram})
    endif()
    if(_result LESS 1)
        set(_result 1)
    endif()
    set(${_out_var} ${_result} PARENT_SCOPE)
endfunction()

# Resolve the uv executable once for all scripts.
# MSBuild/CTest environments on Windows may not inherit the same PATH as an
# interactive shell, so common installation locations are passed as hints.
if(NOT DEFINED OVPHYSX_UV_COMMAND OR OVPHYSX_UV_COMMAND STREQUAL "")
    set(_UV_HINTS
        "$ENV{ProgramData}/chocolatey/bin"
        "$ENV{USERPROFILE}/.local/bin"
        "$ENV{LOCALAPPDATA}/uv/bin"
        "$ENV{USERPROFILE}/.cargo/bin"
    )
    file(GLOB _PY_SCRIPT_DIRS "$ENV{LOCALAPPDATA}/Programs/Python/*/Scripts")
    list(APPEND _UV_HINTS ${_PY_SCRIPT_DIRS})
    # `pip install --user uv` on Windows installs into %APPDATA%\Python\PythonXY\Scripts,
    # which is not on PATH by default and is not one of the locations above.
    file(GLOB _PY_USER_SCRIPT_DIRS "$ENV{APPDATA}/Python/Python*/Scripts")
    list(APPEND _UV_HINTS ${_PY_USER_SCRIPT_DIRS})
    find_program(OVPHYSX_UV_COMMAND
        NAMES uv uv.exe
        HINTS ${_UV_HINTS}
    )
    if(NOT OVPHYSX_UV_COMMAND)
        message(WARNING "uv not found; Python test scripts will fail. Install: https://docs.astral.sh/uv/")
    endif()
endif()

# Standardized output directory: _build/<platform>/<config>/.
set(STANDARD_OUTPUT_DIR "${BUILD_PATH}/${PLATFORM_NAME}/${BUILD_TYPE_LOWER}")

# Resolve the external ovstage package used by SDK tests.
#
# Sets in the caller's scope:
#   OVPHYSX_OVSTAGE_ROOT           - the configured ovstage package root
#   OVPHYSX_OVSTAGE_RUNTIME_DIR    - directory holding libovstage.so / ovstage.dll
#   OVPHYSX_OVSTAGE_PYTHON_DIR     - parent of the importable ovstage python package,
#                                    or "" when the layout carries no python package
function(ovphysx_resolve_ovstage_paths)
    if(NOT OVSTAGE_DIR)
        set(_cache "${BUILD_PATH}/CMakeCache.txt")
        # file(STRINGS) is fatal on a missing file, which would pre-empt the
        # message below in artifact-consumer jobs that have no local _build.
        set(_line "")
        if(EXISTS "${_cache}")
            file(STRINGS "${_cache}" _line REGEX "^_OVPHYSX_OVSTAGE_DIR:INTERNAL=")
        endif()
        if(NOT _line)
            message(FATAL_ERROR "Pass OVSTAGE_DIR or configure ovphysx first.")
        endif()
        list(GET _line 0 _line_first)
        string(REGEX REPLACE "^[^=]+=" "" OVSTAGE_DIR "${_line_first}")
    endif()
    include("${PROJECT_ROOT}/ovruntime/cmake/OvstageDependency.cmake")
    set(OVPHYSX_OVSTAGE_ROOT "${OVSTAGE_DIR}" PARENT_SCOPE)
    set(OVPHYSX_OVSTAGE_RUNTIME_DIR "${OVSTAGE_LIBRARY_DIR}" PARENT_SCOPE)

    # The importable package sits directly under the root in the wheel layout and
    # under python/ in the packaged layout.
    set(_python_dir "")
    foreach(_candidate "${OVSTAGE_DIR}" "${OVSTAGE_DIR}/python")
        if(EXISTS "${_candidate}/ovstage/__init__.py")
            set(_python_dir "${_candidate}")
            break()
        endif()
    endforeach()
    set(OVPHYSX_OVSTAGE_PYTHON_DIR "${_python_dir}" PARENT_SCOPE)
endfunction()

# Generate the Python _version.py from the VERSION file into OUTPUT_DIR.
# Only the wheel staging step uses it. Editable installs resolve the version from
# the repo VERSION file via the __init__.py fallback chain.
# The version is written in PEP 440 format (X.Y.Z-suffix -> X.Y.Z.suffix).
function(generate_python_version_file OUTPUT_DIR)
    set(_VERSION_PY_PATH "${OUTPUT_DIR}/_version.py")
    file(READ "${PROJECT_ROOT}/VERSION" _VERSION_CONTENT)
    string(STRIP "${_VERSION_CONTENT}" _VERSION_CONTENT)
    semver_to_pep440("${_VERSION_CONTENT}")
    apply_build_number("${PEP440_VERSION}" PEP440_VERSION)
    append_branch_local_version("${PEP440_VERSION}" "${PROJECT_ROOT}" PEP440_WITH_LOCAL)
    file(WRITE "${_VERSION_PY_PATH}" "# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.\n# SPDX-License-Identifier: Apache-2.0\n#\n# Auto-generated by cmake from VERSION file\n__version__ = \"${PEP440_WITH_LOCAL}\"\n")
    message(STATUS "Generated ${_VERSION_PY_PATH} with version ${PEP440_WITH_LOCAL}")
endfunction()

# Ensure a uv-managed Python is available and return its path.
# Usage: ensure_uv_managed_python(<version> <out_var>)
function(ensure_uv_managed_python PY_VER OUT_VAR)
    execute_process(
        COMMAND "${OVPHYSX_UV_COMMAND}" python find --managed-python ${PY_VER}
        OUTPUT_VARIABLE _UV_PYTHON_PATH
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_VARIABLE _UV_FIND_STDERR
        RESULT_VARIABLE _PYTHON_FIND_RESULT
    )

    set(_UV_MANAGED_OK FALSE)
    if(_PYTHON_FIND_RESULT EQUAL 0 AND _UV_PYTHON_PATH)
        if(_UV_PYTHON_PATH MATCHES "/uv/python/" OR
           _UV_PYTHON_PATH MATCHES "/\\.local/share/uv/" OR
           _UV_PYTHON_PATH MATCHES "/\\.cache/uv/" OR
           _UV_PYTHON_PATH MATCHES "/Library/Application Support/uv/" OR
           _UV_PYTHON_PATH MATCHES "\\\\uv\\\\python\\\\")
            set(_UV_MANAGED_OK TRUE)
        endif()
    endif()

    if(NOT _UV_MANAGED_OK)
        message(STATUS "Installing Python ${PY_VER} via uv...")
        execute_process(
            COMMAND "${OVPHYSX_UV_COMMAND}" python install --managed-python ${PY_VER}
            OUTPUT_QUIET
            ERROR_VARIABLE _UV_INSTALL_STDERR
            RESULT_VARIABLE _UV_INSTALL_RESULT
        )
        if(NOT _UV_INSTALL_RESULT EQUAL 0)
            message(FATAL_ERROR "Failed to install Python ${PY_VER} via uv (exit code: ${_UV_INSTALL_RESULT})\n"
                                "Error: ${_UV_INSTALL_STDERR}")
        endif()
        execute_process(
            COMMAND "${OVPHYSX_UV_COMMAND}" python find --managed-python ${PY_VER}
            OUTPUT_VARIABLE _UV_PYTHON_PATH
            OUTPUT_STRIP_TRAILING_WHITESPACE
            ERROR_VARIABLE _UV_FIND_STDERR
            RESULT_VARIABLE _PYTHON_FIND_RESULT
        )
        if(NOT _PYTHON_FIND_RESULT EQUAL 0 OR NOT _UV_PYTHON_PATH)
            message(FATAL_ERROR "Failed to locate Python ${PY_VER} after install (exit code: ${_PYTHON_FIND_RESULT})\n"
                                "Error: ${_UV_FIND_STDERR}")
        endif()
        if(NOT (_UV_PYTHON_PATH MATCHES "/uv/python/" OR
                _UV_PYTHON_PATH MATCHES "/\\.local/share/uv/" OR
                _UV_PYTHON_PATH MATCHES "/\\.cache/uv/" OR
                _UV_PYTHON_PATH MATCHES "/Library/Application Support/uv/" OR
                _UV_PYTHON_PATH MATCHES "\\\\uv\\\\python\\\\"))
            message(FATAL_ERROR "uv python find ${PY_VER} resolved to system Python (${_UV_PYTHON_PATH}) after install.")
        endif()
    endif()

    message(STATUS "Python ${PY_VER}: ${_UV_PYTHON_PATH}")
    set(${OUT_VAR} "${_UV_PYTHON_PATH}" PARENT_SCOPE)
endfunction()

function(copy_filtered_extensions SOURCE_EXTS_DIR TARGET_EXT_CACHE DEPS_MANIFEST_PATH TARGET_PYTHON PACKAGE_DEPS_SCRIPT LABEL)
    if(NOT EXISTS "${SOURCE_EXTS_DIR}")
        message(FATAL_ERROR "Could not locate ${SOURCE_EXTS_DIR}")
    endif()
    if(NOT EXISTS "${DEPS_MANIFEST_PATH}")
        message(FATAL_ERROR "deps_manifest.toml not found at ${DEPS_MANIFEST_PATH}")
    endif()

    execute_process(
        COMMAND "${TARGET_PYTHON}" "${PACKAGE_DEPS_SCRIPT}" list-extensions
                --manifest ${DEPS_MANIFEST_PATH}
                --exts-dir ${SOURCE_EXTS_DIR}
                --format=cmake
        OUTPUT_VARIABLE FILTERED_EXTS_RAW
        ERROR_VARIABLE FILTERED_EXTS_ERR
        RESULT_VARIABLE FILTERED_EXTS_RESULT
    )
    if(NOT FILTERED_EXTS_RESULT STREQUAL "0")
        message(STATUS "FILTERED_EXTS_RAW: ${FILTERED_EXTS_RAW}")
        message(STATUS "FILTERED_EXTS_ERR: ${FILTERED_EXTS_ERR}")
        message(FATAL_ERROR "Failed to filter ${LABEL} via deps_manifest.toml (exit code: ${FILTERED_EXTS_RESULT})\n${FILTERED_EXTS_ERR}")
    endif()

    string(STRIP "${FILTERED_EXTS_RAW}" FILTERED_EXTS_RAW)
    set(FILTERED_EXTS "${FILTERED_EXTS_RAW}")
    if(NOT FILTERED_EXTS)
        message(STATUS "  No extensions matched deps_manifest.toml in ${SOURCE_EXTS_DIR}")
        return()
    endif()
    message(STATUS "  Extensions to copy from ${LABEL}: ${FILTERED_EXTS}")

    foreach(EXT_NAME ${FILTERED_EXTS})
        set(EXT_ITEM "${SOURCE_EXTS_DIR}/${EXT_NAME}")
        if(NOT IS_DIRECTORY "${EXT_ITEM}")
            message(FATAL_ERROR
                "Extension not found (expected directory): ${EXT_ITEM} "
                "(EXT_NAME='${EXT_NAME}', SOURCE_EXTS_DIR='${SOURCE_EXTS_DIR}')"
            )
        endif()

        if(WIN32)
            set(EXT_DST "${TARGET_EXT_CACHE}/${EXT_NAME}")
            execute_process(
                COMMAND robocopy "${EXT_ITEM}" "${EXT_DST}" /E /NFL /NDL /NJH /nc /ns /np
                RESULT_VARIABLE ROBOCOPY_RESULT
            )
            if(ROBOCOPY_RESULT GREATER 7)
                message(FATAL_ERROR "Failed to copy ${EXT_NAME} from ${LABEL} (robocopy exit code: ${ROBOCOPY_RESULT})")
            endif()
        else()
            file(COPY "${EXT_ITEM}" DESTINATION "${TARGET_EXT_CACHE}")
        endif()
        message(STATUS "  [OK] ${EXT_NAME} copied successfully to ${TARGET_EXT_CACHE}/${EXT_NAME}")
    endforeach()
endfunction()

# Strip ELF symbols and compiler comments under a root directory.
# Usage:
#   strip_unstripped_elf_binaries(<root_dir> <label>)
# - root_dir: directory tree to scan for *.so* files
# - label: short text used in status/error messages
#
# readelf identifies ELF files, unstripped symbols (SYMTAB), and .comment. The
# latter can contain private compiler build URLs even in stripped dependencies.
# The pinned builder image has binutils and does not have the libmagic `file` tool.
function(strip_unstripped_elf_binaries ROOT_DIR LABEL)
    if(WIN32)
        message(STATUS "Skipping ELF stripping for ${LABEL} on Windows")
        return()
    endif()

    execute_process(
        COMMAND readelf --version
        OUTPUT_QUIET
        ERROR_QUIET
        RESULT_VARIABLE READELF_TOOL_RESULT
    )
    if(NOT READELF_TOOL_RESULT EQUAL 0)
        message(FATAL_ERROR
            "readelf not found -- required to detect unstripped ELF binaries in ${LABEL}.\n"
            "Install binutils: apt-get install binutils")
    endif()

    # Probed here rather than at first use. A missing strip only surfaces as an
    # empty per-file error further down, which says nothing about binutils.
    execute_process(
        COMMAND strip --version
        OUTPUT_QUIET
        ERROR_QUIET
        RESULT_VARIABLE STRIP_TOOL_RESULT
    )
    if(NOT STRIP_TOOL_RESULT EQUAL 0)
        message(FATAL_ERROR
            "strip not found -- required to strip ELF binaries in ${LABEL}.\n"
            "Install binutils: apt-get install binutils")
    endif()

    message(STATUS "Stripping symbols and compiler comments from libraries in ${LABEL}...")
    file(GLOB_RECURSE ELF_CANDIDATES "${ROOT_DIR}/*.so*")
    set(FILES_TO_STRIP "")
    set(FILE_INSPECTION_FAILURES "")
    set(ELF_FILES_COUNT 0)

    foreach(FILE_PATH ${ELF_CANDIDATES})
        if(IS_DIRECTORY "${FILE_PATH}")
            continue()
        endif()

        # One readelf call checks the ELF header, SYMTAB, and .comment sections.
        # .dynsym (DYNSYM) stays after strip --strip-unneeded and is not a match.
        execute_process(
            COMMAND readelf -h -S -W "${FILE_PATH}"
            OUTPUT_VARIABLE READELF_OUT
            OUTPUT_STRIP_TRAILING_WHITESPACE
            ERROR_VARIABLE READELF_ERR
            RESULT_VARIABLE READELF_RESULT
        )
        if(NOT READELF_RESULT EQUAL 0)
            # Non-ELF *.so* names are not strip candidates. Other readelf
            # failures still stop the strip step.
            if(READELF_ERR MATCHES "Not an ELF file|Failed to read file")
                continue()
            endif()
            string(STRIP "${READELF_ERR}" READELF_ERR_STRIPPED)
            if(READELF_ERR_STRIPPED STREQUAL "")
                set(READELF_ERR_STRIPPED "<no stderr output>")
            endif()
            list(APPEND FILE_INSPECTION_FAILURES "${FILE_PATH}: ${READELF_ERR_STRIPPED}")
            continue()
        endif()

        if(READELF_OUT MATCHES "ELF Header")
            math(EXPR ELF_FILES_COUNT "${ELF_FILES_COUNT} + 1")
            if(READELF_OUT MATCHES " SYMTAB " OR READELF_OUT MATCHES "[ ]\\.comment[ ]")
                list(APPEND FILES_TO_STRIP "${FILE_PATH}")
            endif()
        endif()
    endforeach()

    list(LENGTH FILE_INSPECTION_FAILURES FILE_INSPECTION_FAILURE_COUNT)
    if(FILE_INSPECTION_FAILURE_COUNT GREATER 0)
        message(STATUS "Failed to inspect ${FILE_INSPECTION_FAILURE_COUNT} files with readelf in ${LABEL}:")
        foreach(FAILED_INSPECTION ${FILE_INSPECTION_FAILURES})
            message(STATUS "  - ${FAILED_INSPECTION}")
        endforeach()
        message(FATAL_ERROR "Cannot continue stripping in ${LABEL}: readelf inspection failed")
    endif()

    list(LENGTH FILES_TO_STRIP STRIP_COUNT)
    if(STRIP_COUNT GREATER 0)
        message(STATUS "Stripping ${STRIP_COUNT} libraries (out of ${ELF_FILES_COUNT} ELF libraries) in ${LABEL}")
        set(STRIP_FAILURES "")
        foreach(SO_FILE ${FILES_TO_STRIP})
            execute_process(
                COMMAND strip --strip-unneeded --remove-section=.comment "${SO_FILE}"
                OUTPUT_QUIET
                ERROR_VARIABLE STRIP_ERROR
                RESULT_VARIABLE STRIP_RESULT
            )
            if(NOT STRIP_RESULT EQUAL 0)
                string(STRIP "${STRIP_ERROR}" STRIP_ERROR_STRIPPED)
                if(STRIP_ERROR_STRIPPED STREQUAL "")
                    set(STRIP_ERROR_STRIPPED "<no stderr output>")
                endif()
                list(APPEND STRIP_FAILURES "${SO_FILE}: ${STRIP_ERROR_STRIPPED}")
            endif()
        endforeach()

        list(LENGTH STRIP_FAILURES STRIP_FAILURE_COUNT)
        if(STRIP_FAILURE_COUNT GREATER 0)
            message(STATUS "Failed to strip ${STRIP_FAILURE_COUNT} libraries in ${LABEL}:")
            foreach(FAILED_STRIP ${STRIP_FAILURES})
                message(STATUS "  - ${FAILED_STRIP}")
            endforeach()
            message(FATAL_ERROR "Cannot continue: strip failed in ${LABEL}")
        endif()
    else()
        message(STATUS "All ELF libraries are already stripped (${ELF_FILES_COUNT} checked) in ${LABEL}")
    endif()
endfunction()

# ============================================================================
# ABI baseline enforcement for shipped binaries (Linux only).
# ============================================================================
# Ubuntu 22.04 LTS (glibc 2.35, GCC 11 / GLIBCXX_3.4.30) is the minimum
# supported platform. It is the oldest Ubuntu LTS still in standard support and
# matches the CI Docker images used by both ovphysx and the PhysX SDK. Pinning
# to this baseline means the SDK tarball and wheel work out of the box on
# Ubuntu 22.04+ and any distro with glibc >= 2.35 (RHEL 9, Debian 12, etc.)
# without requiring users to upgrade system libraries.
# No .so file in a release artifact may require newer versions.
set(GLIBC_BASELINE   "2.35")
set(GLIBCXX_BASELINE "3.4.30")

# Verify that no ELF binary under ROOT_DIR requires a GLIBC or GLIBCXX
# version above the configured baseline.
#
# Uses readelf --version-info to inspect the .gnu.version_r (required)
# section. Ignores the .gnu.version_d (defined/provided) section and
# GLIBC_PRIVATE entries.
#
# Usage:
#   verify_glibc_baseline(<root_dir> <label>)
#
# Controlled by:
#   SKIP_GLIBC_CHECK  Set to ON to skip (useful for local dev on a newer OS).
#   May be passed as a -D variable or as an environment variable. The env-var
#   form is what lets validate_all.cmake forward the flag through its
#   subprocess chain (cmake -P build.cmake -> cmake --build --target
#   validate_all -> install_sdk -> cmake -P install.cmake), since the inner
#   custom-target invocations of install.cmake do not see -D flags from the
#   top.
function(verify_glibc_baseline ROOT_DIR LABEL)
    if(WIN32)
        message(STATUS "Skipping glibc baseline check for ${LABEL} on Windows")
        return()
    endif()
    if(SKIP_GLIBC_CHECK)
        message(STATUS "Skipping glibc baseline check for ${LABEL} (SKIP_GLIBC_CHECK set)")
        return()
    elseif(DEFINED ENV{SKIP_GLIBC_CHECK} AND "$ENV{SKIP_GLIBC_CHECK}")
        # Distinct message so a stale shell env (e.g. left over from a previous
        # debug session) does not silently skip the check on a direct cmake -P run.
        message(STATUS "Skipping glibc baseline check for ${LABEL} (SKIP_GLIBC_CHECK from environment)")
        return()
    endif()

    execute_process(
        COMMAND readelf --version
        OUTPUT_QUIET
        ERROR_QUIET
        RESULT_VARIABLE _READELF_RESULT
    )
    if(NOT _READELF_RESULT EQUAL 0)
        message(FATAL_ERROR
            "readelf not found -- required for glibc baseline verification.\n"
            "Install binutils: apt-get install binutils")
    endif()

    message(STATUS "Verifying ABI baseline for ${LABEL} (GLIBC <= ${GLIBC_BASELINE}, GLIBCXX <= ${GLIBCXX_BASELINE})...")
    file(GLOB_RECURSE _ELF_CANDIDATES "${ROOT_DIR}/*.so*")
    set(_VIOLATIONS "")
    set(_CHECKED 0)

    foreach(_FILE ${_ELF_CANDIDATES})
        if(IS_DIRECTORY "${_FILE}")
            continue()
        endif()

        # readelf -h is a quick ELF check. Non-ELF files (e.g. text stubs) make
        # readelf exit non-zero and are skipped. This also avoids a dependency
        # on the 'file' command for the ELF-detection step.
        execute_process(
            COMMAND readelf -h "${_FILE}"
            OUTPUT_QUIET
            ERROR_QUIET
            RESULT_VARIABLE _HDR_RESULT
        )
        if(NOT _HDR_RESULT EQUAL 0)
            continue()
        endif()

        math(EXPR _CHECKED "${_CHECKED} + 1")

        # readelf --version-info prints both .gnu.version_d (defined) and
        # .gnu.version_r (required). Only the required section matters here.
        # LC_ALL=C keeps the section headers in English.
        set(ENV{LC_ALL} "C")
        execute_process(
            COMMAND readelf --version-info "${_FILE}"
            OUTPUT_VARIABLE _VI_OUTPUT
            ERROR_QUIET
            RESULT_VARIABLE _VI_RESULT
        )
        if(NOT _VI_RESULT EQUAL 0)
            continue()
        endif()

        # Only the "Version needs" (required) section is parsed, not
        # "Version definition" (provided) or "Version symbols".
        set(_IN_NEEDS FALSE)
        string(REPLACE "\n" ";" _VI_LINES "${_VI_OUTPUT}")
        foreach(_LINE ${_VI_LINES})
            if(_LINE MATCHES "Version needs section")
                set(_IN_NEEDS TRUE)
            elseif(_LINE MATCHES "Version definition section" OR
                   _LINE MATCHES "Version symbols section")
                set(_IN_NEEDS FALSE)
            endif()
            if(NOT _IN_NEEDS)
                continue()
            endif()

            # Match "Name: GLIBC_X.Y.Z" or "Name: GLIBCXX_X.Y.Z".
            # The numeric-only regex naturally excludes GLIBC_PRIVATE.
            if(_LINE MATCHES "Name: GLIBC_([0-9]+\\.[0-9]+(\\.[0-9]+)?)")
                set(_VER "${CMAKE_MATCH_1}")
                if("${_VER}" VERSION_GREATER "${GLIBC_BASELINE}")
                    file(RELATIVE_PATH _REL "${ROOT_DIR}" "${_FILE}")
                    list(APPEND _VIOLATIONS "${_REL}: requires GLIBC_${_VER} (baseline: ${GLIBC_BASELINE})")
                endif()
            elseif(_LINE MATCHES "Name: GLIBCXX_([0-9]+\\.[0-9]+(\\.[0-9]+)?)")
                set(_VER "${CMAKE_MATCH_1}")
                if("${_VER}" VERSION_GREATER "${GLIBCXX_BASELINE}")
                    file(RELATIVE_PATH _REL "${ROOT_DIR}" "${_FILE}")
                    list(APPEND _VIOLATIONS "${_REL}: requires GLIBCXX_${_VER} (baseline: ${GLIBCXX_BASELINE})")
                endif()
            endif()
        endforeach()
    endforeach()

    list(LENGTH _VIOLATIONS _VIOLATION_COUNT)
    if(_VIOLATION_COUNT GREATER 0)
        list(REMOVE_DUPLICATES _VIOLATIONS)
        list(LENGTH _VIOLATIONS _VIOLATION_COUNT)
        message(STATUS "")
        message(STATUS "ABI BASELINE VIOLATIONS in ${LABEL} (${_VIOLATION_COUNT} issues):")
        foreach(_V ${_VIOLATIONS})
            message(STATUS "  - ${_V}")
        endforeach()
        message(STATUS "")
        message(FATAL_ERROR
            "ABI baseline check failed for ${LABEL}.\n"
            "  ${_VIOLATION_COUNT} binary(ies) require a newer glibc/libstdc++ than the target baseline.\n"
            "  Baseline: GLIBC_${GLIBC_BASELINE}, GLIBCXX_${GLIBCXX_BASELINE} (Ubuntu 22.04)\n"
            "  Build inside a container with glibc ${GLIBC_BASELINE} to fix.\n"
            "  To skip this check for local development: cmake -DSKIP_GLIBC_CHECK=ON -P ...")
    else()
        message(STATUS "ABI baseline OK: ${_CHECKED} ELF binaries checked, all within GLIBC_${GLIBC_BASELINE} / GLIBCXX_${GLIBCXX_BASELINE}")
    endif()
endfunction()
