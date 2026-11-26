<!-- SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved. -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

---
id: REQ-PYTHON-OVSTAGE-LOAD-001
title: Wheel Load Names a Mismatched ovstage
status: implemented
owner: ovphysx
---

## Description

A wheel load whose installed ovstage does not satisfy the ovstage requirement
declared by the ovphysx distribution fails before the native library is mapped.
The `OSError` names ovstage and tells the caller to reinstall the pinned
ovstage. A mismatched ovstage still does not load.

The check reads `importlib.metadata` for the installed distributions. It runs
only when `_load_library` would use this wheel's library, including an
`OVPHYSX_LIB` that resolves to that same file. An external `OVPHYSX_LIB` is an
SDK runtime and is not compared with the wheel pin.

If the pin check does not apply and the bundled library still fails to load,
the raised `OSError` includes that bundled failure. When the bundled failure
names ovstage, the message tells the caller to reinstall the pinned ovstage
instead of suggesting `OVPHYSX_LIB`.

## Acceptance Criteria

- AC-1: **Mismatched pin.** When the wheel's declared ovstage requirement does
  not accept the installed ovstage version, `_load_library` raises `OSError`
  before preloading ovstage and before loading the native library. The message
  names `ovstage`, the installed version, and the requirement, and tells the
  caller to reinstall the pinned ovstage.
- AC-2: **Missing ovstage.** When that requirement is declared and ovstage is
  not installed, `_load_library` raises `OSError` before those loads. The
  message names the requirement and tells the caller to reinstall the pinned
  ovstage.
- AC-3: **Pin not applied.** Loading continues when the installed ovstage
  satisfies the requirement, when ovphysx has no distribution metadata, when
  that metadata declares no applicable ovstage requirement, and when
  `OVPHYSX_LIB` names a library other than this wheel's.
- AC-4: **Bundled failure stays visible.** When the bundled library is loaded
  and that load fails, the raised `OSError` includes the bundled failure text.
  If that text names ovstage, the message tells the caller to reinstall the
  pinned ovstage and does not suggest `OVPHYSX_LIB`. A bundled failure that
  does not name ovstage keeps the missing-library guidance that suggests
  `OVPHYSX_LIB`.

## Known limitations

A distribution whose metadata matches the pin can still carry a binary that
does not export the symbols this library needs. That failure is reported from
the loader text. If that text does not name ovstage, AC-4 keeps the
missing-library guidance.

## Test References

- [TEST-PYTHON-OVSTAGE-LOAD-001](../../tests/python/TEST-PYTHON-OVSTAGE-LOAD-001.md)

## Code References

- `ovphysx/python/ovphysx/_bindings.py` — `_ovstage_pin_error`, `_load_failure`, and `_load_library` (AC-1 through AC-4).
- `ovphysx/tests/python_tests/test_bindings_internal.py` — wheel-load pin and bundled-failure cases (AC-1 through AC-4).

## Dependencies

- None
