# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""CPU-only warmup prepares attached objects without integrating them."""

# @implements REQ-CAPI-WARMUP-001
# @covers AC-1
# @maps_to TEST-CAPI-WARMUP-001

import numpy as np
from ovphysx.types import SimObjectType
from test_cpu_scene_warmup import test_cpu_scene_warmup_preserves_articulation
from test_ovstage_drain import _drain_scalar, _read, _rigid_usda
from test_utils import attach_usd_with_ovstage


def test_cpu_warmup_applies_pending_mass(physx_sdk, tmp_path):
    stage = attach_usd_with_ovstage(physx_sdk, _rigid_usda(tmp_path))
    _drain_scalar(physx_sdk, stage, "/World/Body", "physics:velocity", [1, 0, 0], 2)
    _drain_scalar(physx_sdk, stage, "/World/Body", "physics:mass", [5], 3)

    physx_sdk.warmup()

    np.testing.assert_array_equal(_read(physx_sdk, SimObjectType.RIGID_BODY, "mass", 1), [[5]])
    np.testing.assert_array_equal(_read(physx_sdk, SimObjectType.RIGID_BODY, "position", 3), [[0, 0, 0]])
    np.testing.assert_array_equal(_read(physx_sdk, SimObjectType.RIGID_BODY, "linearVelocity", 3), [[1, 0, 0]])
