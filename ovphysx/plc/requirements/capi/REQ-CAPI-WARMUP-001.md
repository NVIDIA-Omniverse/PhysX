<!-- SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved. -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

---
id: REQ-CAPI-WARMUP-001
title: CPU Warmup Preserves Simulation State
status: implemented
owner: ovphysx
---

## Description

Warmup completes pending object construction without integrating an attachment
whose scenes all use CPU dynamics. This applies to `ovphysx_warmup` and the
automatic warmup used by legacy tensor bindings.

## Acceptance Criteria

- AC-1: Warmup completes deferred articulation insertion and pending mass updates
  on CPU-only attachments without changing body poses or velocities through
  simulation. This holds for both process-wide CPU mode and scenes authored to
  use CPU dynamics.
- AC-2: The decision uses the attached scenes' actual dynamics modes. Attachments
  containing a GPU dynamics scene retain the existing simulation warmup for all
  their scenes.
- AC-3: Successful CPU warmup records completion for the attachment. Repeated
  calls do not simulate, and the existing prohibition on cloning after warmup
  remains in effect.

## Test References

- [TEST-CAPI-WARMUP-001](../../tests/capi/TEST-CAPI-WARMUP-001.md)

## Code References

- `ovphysx/src/ovphysx/ovphysxTensorBinding.cpp` (`ovphysx_warmup_if_needed`)
- `ovphysx/include/ovphysx/ovphysx.h` (`ovphysx_warmup`)
- `ovphysx/tests/python_tests/test_cpu_scene_warmup.py`
- `ovphysx/tests/python_tests/cpu_tests/test_cpu_warmup.py`
- `ovphysx/tests/python_tests/test_gpu_lifecycle_advanced.py`

## Dependencies

- None
