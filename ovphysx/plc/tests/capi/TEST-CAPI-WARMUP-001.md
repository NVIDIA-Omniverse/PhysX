<!-- SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved. -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

---
id: TEST-CAPI-WARMUP-001
maps_to: REQ-CAPI-WARMUP-001
type: integration
---

## Scenario

Warmup leaves a translated CPU Ant articulation at rest and ready to simulate.
The automated case is `test_cpu_scene_warmup_preserves_articulation` in
`ovphysx/tests/python_tests/test_cpu_scene_warmup.py`, also collected by
`ovphysx/tests/python_tests/cpu_tests/test_cpu_warmup.py` under hard CPU mode.

## Given

- An Ant at x = 0, 2, 4 or 8 above a ground plane, with CPU dynamics, MBP
  broadphase and the TGS solver.
- A completed attachment with no explicit simulation step.

## When

- Call `warmup()` twice and read articulation root velocity after each call.
- Advance eight steps of 1/120 second and read all link positions after each.

## Then

- The articulation is available and root linear velocity is exactly zero after
  each warmup call (REQ AC-1, AC-3).
- Every step returns nine finite link positions with z between -0.1 and 2
  (REQ AC-1).

The companion case
`ovphysx/tests/python_tests/cpu_tests/test_cpu_warmup.py::test_cpu_warmup_applies_pending_mass`
drains authored mass and velocity changes before warmup, then requires the
new mass and velocity with an unchanged body position (REQ AC-1).

The companion case
`ovphysx/tests/python_tests/test_gpu_lifecycle_advanced.py::test_warmup_keeps_gpu_initialization_with_cpu_scene`
attaches a CPU scene and a GPU scene, calls warmup, then requires one CUDA
rigid-body position row matching its authored (1, 2, 3) position with `atol=1e-6`.
A CPU body in the same attachment must gain vertical velocity -1e-8 from
gravity 10 over the retained 1 ns warmup, proving that both scenes advance
(REQ AC-2).

Automatic legacy warmup is checked by source inspection: both entry paths
share `ovphysx_warmup_if_needed`. CPU completion sets the same per-attachment
flags used by clone admission (REQ AC-3); the existing rejection case is
`ovphysx/tests/python_tests/test_clone.py::test_clone_after_warmup_raises_runtime_error`.
