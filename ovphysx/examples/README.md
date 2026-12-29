<!-- SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved. -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Examples by Task

Choose a task; its guide provides setup and run instructions.

| Task | Guide | Python source | Native source |
|---|---|---|---|
| First simulation | [Quickstarts](../README.md#getting-started) | [hello_world.py](../tests/python_samples/hello_world.py) | [hello_world_c](../tests/c_samples/hello_world_c/main.c) |
| Read simulation data | [Output reads](../skills/ovphysx-output-read/SKILL.md) | [output_read.py](../tests/python_samples/output_read.py) | [output_read_c](../tests/c_samples/output_read_c/main.c) |
| Did two bodies collide on DirectGPU? | [Pair impact and troubleshooting](../docs/common_tasks/contacts.md#did-two-bodies-collide-on-directgpu) | [first_pair_impact.py](../tests/python_samples/first_pair_impact.py) | — |
| Write controls and state | [Session writes](../skills/ovphysx-session-write/SKILL.md) | [session_write.py](../tests/python_samples/session_write.py) | [C write guide](../skills/ovphysx-session-write/references/c_api.md) |
| Clone environments | [Cloning](../docs/tutorials/cloning.md) | [clone.py](../tests/python_samples/clone.py) | [clone_c](../tests/c_samples/clone_c/main.c) |
| Record and inspect simulation | [OmniPVD recording](../docs/tutorials/omnipvd_recording.md) | [omnipvd_inspection.py](../tests/python_samples/omnipvd_inspection.py) | [omnipvd_recording_cpp](../tests/c_samples/omnipvd_recording_cpp) |

Links point to source files. Installed samples are under
`ovphysx/samples/` in the wheel and `samples/` in the native SDK.

## Release compatibility

Use samples and API references from the same release as your wheel or SDK.
