<!-- SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved. -->
<!-- SPDX-License-Identifier: Apache-2.0 -->

# Agent Skills

Give your assistant the selected `SKILL.md` and its reference files.
Each skill lists its prerequisites and instructions.

| Task | Skill |
|---|---|
| Attach a scene, simulate and clean up | [Basic workflow](ovphysx-basic-workflow/SKILL.md) |
| Author USD physics scenes | [USD authoring](ovphysx-usd-authoring/SKILL.md) |
| Read simulation data | [Output reads](ovphysx-output-read/SKILL.md) |
| Write controls and state | [Session writes](ovphysx-session-write/SKILL.md) |
| Clone environments before simulation | [Environment cloning](ovphysx-clone-environments/SKILL.md) |
| Record and inspect OmniPVD captures | [OVD investigation](ovphysx-ovd-investigation/SKILL.md) |

Locate installed skills with `python -m ovphysx --skills-path`; native SDKs
include them under `skills/`. Install OVPhysX separately using the
[Python](../docs/getting_started/install.md) or [native SDK](../docs/tutorials/quickstart.md) instructions.
