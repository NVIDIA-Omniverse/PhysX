<!-- SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved. -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

---
id: REQ-PYTHON-CONFIG-001
title: Python Config Setters Reject Non-Member Keys
status: implemented
owner: ovphysx
---

## Description

`set_global_config` and `PhysX.set_config` accept only a member of
`GlobalConfigKey` or `ConfigKey`. The native key is a 32-bit C enum, so a
Python integer that is not a member can share a member's low 32 bits and
would otherwise select that setting. Membership is resolved before the
native call. A rejected key leaves the previous value unchanged.

Bootstrapped from a bug fix where an out-of-range key was accepted and
changed `NUM_THREADS`.

## Acceptance Criteria

- AC-1: `set_global_config` with a `GlobalConfigKey` member, or an `int`
  equal to one, stores that member's value. A key that is not a member,
  including `4294967299`, `-4294967293`, `2147483647`, and `-1`, raises
  `ValueError` before the native call. Every process-global setting,
  including `NUM_THREADS`, is unchanged.
- AC-2: `PhysX.set_config` with a `ConfigKey` member, or an `int` equal to
  one, stores that member's value on that instance. A key that is not a
  member, including `4295032832` and `-4294901760`, raises `ValueError`
  before the native call. That instance's `ACTIVE_CUDA_GPUS` value is
  unchanged.

## Test References

- TEST-PYTHON-CONFIG-001
- ovphysx/tests/python_tests/lifecycle_tests/test_config_global.py (`test_scoped_config_global_and_instance_paths`)

## Code References

- ovphysx/python/ovphysx/api.py (`set_global_config`, `PhysX.set_config`) — AC-1, AC-2
- ovphysx/python/ovphysx/types.py (`GlobalConfigKey`, `ConfigKey`) — AC-1, AC-2

## Dependencies

- None
