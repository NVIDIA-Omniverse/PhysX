<!-- SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved. -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

---
id: TEST-PYTHON-OVSTAGE-LOAD-001
maps_to: REQ-PYTHON-OVSTAGE-LOAD-001
type: unit
---

## Scenario

`_load_library` reports an ovstage pin or bundled ovstage failure for a wheel
load, and leaves every other load path unchanged.

## Given

- Distribution metadata stubbed to an exact `ovstage==` requirement and an
  installed ovstage version, to no installed ovstage, to no ovphysx metadata,
  or to a requirement that does not apply.
- `_NativeLibrary` and the ovstage preload replaced so a refused load cannot
  map a library.
- A bundled load whose `OSError` either names ovstage or does not.
- An `OVPHYSX_LIB` that points outside the wheel, with a mismatched pin.

## When

The tests call `_load_library` for each of those fixtures.

## Then

- A mismatched pin raises `OSError` before preload and before `_NativeLibrary`.
  The message names both versions and tells the caller to reinstall the pinned
  ovstage. (REQ AC-1)
- A missing ovstage raises `OSError` before those calls. The message names the
  requirement and tells the caller to reinstall the pinned ovstage. (REQ AC-2)
- A matching pin, missing ovphysx metadata, a non-ovstage requirement, and an
  inapplicable ovstage marker all load the native library. An external
  `OVPHYSX_LIB` loads despite a mismatched pin. (REQ AC-3)
- A bundled `OSError` that names ovstage is included in the raised error, which
  tells the caller to reinstall the pinned ovstage and does not suggest
  `OVPHYSX_LIB`. A bundled `OSError` that does not name ovstage is included and
  the missing-library guidance still suggests `OVPHYSX_LIB`. (REQ AC-4)

## Test Location

- `ovphysx/tests/python_tests/test_bindings_internal.py`
