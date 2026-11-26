<!-- SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved. -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

---
id: TEST-PYTHON-CONFIG-001
maps_to: REQ-PYTHON-CONFIG-001
type: unit
---

## Scenario

Python config setters reject a key that is not a member of the matching enum,
including values whose low 32 bits alias a real member, and a member key still
stores its own value.

## Given

- One process, with one `PhysX` create/destroy cycle later in the same test.
- `NUM_THREADS` is 2, and every `GlobalConfigKey` member has been read.
- One live instance whose `ACTIVE_CUDA_GPUS` is `"0"`. GPU use is disabled.

## When

- `set_global_config(key, 6)` is called for `4294967299`, `-4294967293`,
  `2147483647`, and `-1`.
- `set_global_config(GlobalConfigKey.NUM_THREADS, 4)` then
  `set_global_config(GlobalConfigKey.NUM_THREADS, 2)`.
- `PhysX.set_config(key, "9")` is called for `4295032832` and `-4294901760`.
- `PhysX.set_config(ConfigKey.ACTIVE_CUDA_GPUS, "1")` then `"0"`.

## Then

- Each non-member global key raises `ValueError` (`not a valid GlobalConfigKey`).
  A snapshot of every `GlobalConfigKey` member, including `NUM_THREADS` at 2,
  is unchanged (REQ AC-1).
- `NUM_THREADS` then reads 4, then 2 (REQ AC-1).
- Each non-member instance key raises `ValueError` (`not a valid ConfigKey`).
  `ACTIVE_CUDA_GPUS` stays `"0"` (REQ AC-2).
- `ACTIVE_CUDA_GPUS` then reads `"1"`, then `"0"` (REQ AC-2).

## Coverage

- `ovphysx/tests/python_tests/lifecycle_tests/test_config_global.py` —
  `test_scoped_config_global_and_instance_paths`
