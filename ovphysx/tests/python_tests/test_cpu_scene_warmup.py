# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""CPU scene warmup must not inject a simulation step (NVBug 7082681)."""

# @implements REQ-CAPI-WARMUP-001
# @covers AC-1 AC-3
# @maps_to TEST-CAPI-WARMUP-001

from pathlib import Path

import numpy as np
import pytest
from ovphysx.types import SimObjectType
from test_utils import data_path, load_usd_with_ovstage


@pytest.mark.parametrize("x", [0, 2, 4, 8])
def test_cpu_scene_warmup_preserves_articulation(physx_sdk, tmp_path, x):
    scene = tmp_path / "ant.usda"
    scene.write_text(f'''#usda 1.0
(
    defaultPrim = "World"
    metersPerUnit = 1
    upAxis = "Z"
)
def Xform "World"
{{
    def PhysicsScene "physicsScene" (
        prepend apiSchemas = ["PhysxSceneAPI"]
    )
    {{
        vector3f physics:gravityDirection = (0, 0, -1)
        float physics:gravityMagnitude = 9.81
        bool physxScene:enableGPUDynamics = false
        uniform token physxScene:broadphaseType = "MBP"
        uniform token physxScene:solverType = "TGS"
    }}
    def Plane "GroundPlane" (
        prepend apiSchemas = ["PhysicsCollisionAPI"]
    )
    {{
        uniform token axis = "Z"
    }}
    def Xform "ant" (
        prepend references = @{Path(data_path("Ant.usda")).as_posix()}@</ant>
    )
    {{
        double3 xformOp:translate = ({x}, 0, 0.5)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }}
}}
''', encoding="utf-8")
    load_usd_with_ovstage(physx_sdk, str(scene))
    physx_sdk.wait_all()

    # Warmup must complete deferred articulation insertion without integrating it.
    for _ in range(2):
        physx_sdk.warmup()
        with physx_sdk.read_sync(SimObjectType.ARTICULATION, ["rootLinearVelocity"]) as result:
            assert len(result.groups) == 1
            np.testing.assert_array_equal(result.groups[0].tensors[0].numpy(), 0)

    for _ in range(8):
        physx_sdk.step_sync(1.0 / 120.0)
        with physx_sdk.read_sync(SimObjectType.ARTICULATION_LINK, ["position"]) as result:
            positions = np.concatenate([g.tensors[0].numpy().reshape(-1, 3) for g in result.groups])
            assert positions.shape == (9, 3)
            assert np.isfinite(positions).all()
            assert np.all((positions[:, 2] > -0.1) & (positions[:, 2] < 2))
