# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

# @implements REQ-PARSE-CONSUMER-001
# @covers AC-25
# @maps_to TEST-PARSE-CONSUMER-001

"""One stage simulates to the same result in every fresh process, whatever is populated beside physics."""

import json
import os
import subprocess
import sys
import textwrap

import pytest

# Populates the stage, with or without the RENDERING domain beside physics, simulates on the
# CPU and writes the rigid body positions in read order. With RENDERING, ovstage returns the
# prims of 64 or more bodies in an order that differs from process to process.
_CHILD_SCRIPT = textwrap.dedent(
    """
    import json
    import sys

    import numpy as np

    import ovphysx
    import ovstage
    from ovphysx.population import physics_population_descs
    from ovphysx.types import ObjectScope, SimObjectType
    from schema_support import physx_schema_paths

    usd_path, result_path, rendering = sys.argv[1], sys.argv[2], sys.argv[3] == "1"
    ovstage.population.register_usd_schemas([str(p) for p in physx_schema_paths()])
    ovphysx.PhysX.set_cpu_mode(True)
    physx = ovphysx.PhysX()
    stage = ovstage.Stage("ovphysx-repeatable-load")
    try:
        ovstage.population.open_usd_with_desc(
            stage,
            usd_path,
            ordinal=1,
            time=ovstage.population.DEFAULT_TIME,
            descs=physics_population_descs(rendering=rendering),
        )
        stage.advance_write_floor(ordinal=1).wait()
        physx.wait_task(physx.attach_ovstage(stage, read_ordinal=1))
        for _ in range(200):
            physx.step(1.0 / 60.0)
            physx.wait_all()

        rows = []
        with physx.read_sync(SimObjectType.RIGID_BODY, ["position"], scope=ObjectScope.ALL) as result:
            with ovstage.PathDictionary(stage) as paths:
                for group in result.groups:
                    if group.is_delete or group.is_array or not group.tensors:
                        continue
                    values = np.array(group.tensors[0].numpy())
                    handles = paths.get_paths(group.prim_list)
                    for row in range(group.prim_count):
                        path = paths.path_to_string(handles[group.prim_offset + row])
                        rows.append([path, values[row].tobytes().hex()])
                    del values, handles
                group = None
            del result
        with open(result_path, "w", encoding="utf-8") as out:
            json.dump(rows, out)
    finally:
        physx.wait_all()
        if physx.is_stage_attached(stage):
            physx.wait_task(physx.detach_ovstage())
        stage.destroy()
        physx.destroy()
    """
)


def _cube(path_name: str, apis: str, position, indent: int, mass: bool = False) -> str:
    pad = " " * indent
    return (
        f'{pad}def Cube "{path_name}" (\n{pad}    prepend apiSchemas = [{apis}]\n{pad})\n{pad}{{\n'
        f"{pad}    double size = 0.2\n"
        f"{pad}    float3[] extent = [(-0.1, -0.1, -0.1), (0.1, 0.1, 0.1)]\n"
        + (f"{pad}    float physics:mass = 1.0\n" if mass else "")
        + f"{pad}    double3 xformOp:translate = ({position[0]}, {position[1]}, {position[2]})\n"
        f'{pad}    uniform token[] xformOpOrder = ["xformOp:translate"]\n{pad}}}\n\n'
    )


def _pile_scene(layout: str) -> str:
    """125 units that fall onto a slab and pile up: bodies with one collider, bodies with
    three colliders and pairs of bodies joined by a revolute joint, 166 rigid bodies in all.

    The layouts hold the same units at the same places and differ in how they are written:
    "name_order" writes them in the order of their zero-padded names, "scattered" writes
    those names in another order, and "unpadded" names them Unit0 to Unit124, so that
    their path order (Unit10 before Unit2) is not the order they are written in."""
    body = '"PhysicsRigidBodyAPI", "PhysicsMassAPI"'
    collider = '"PhysicsCollisionAPI"'
    usda = (
        '#usda 1.0\n(\n    defaultPrim = "World"\n    metersPerUnit = 1\n    kilogramsPerUnit = 1\n'
        '    upAxis = "Y"\n)\n\n'
        'def Xform "World"\n{\n'
        '    def PhysicsScene "PhysicsScene" (\n        prepend apiSchemas = ["PhysxSceneAPI"]\n    )\n    {\n'
        "        vector3f physics:gravityDirection = (0, -1, 0)\n"
        "        float physics:gravityMagnitude = 9.81\n"
        "        bool physxScene:enableGPUDynamics = false\n"
        '        uniform token physxScene:broadphaseType = "SAP"\n'
        "    }\n\n"
        f'    def Cube "Ground" (\n        prepend apiSchemas = [{collider}]\n    )\n    {{\n'
        "        double size = 1\n"
        "        float3[] extent = [(-0.5, -0.5, -0.5), (0.5, 0.5, 0.5)]\n"
        "        double3 xformOp:translate = (0, -0.5, 0)\n"
        "        float3 xformOp:scale = (200.0, 1, 200.0)\n"
        '        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]\n'
        "    }\n\n"
    )
    written = [(k * 37) % 125 for k in range(125)] if layout == "scattered" else range(125)
    for i in written:
        column, row, layer = i % 5, (i // 5) % 5, i // 25
        # A small lean per layer, so that the units topple into each other.
        position = (column * 0.5 - 1.25 + 0.03 * layer, 1.0 + layer * 0.5, row * 0.5 - 1.25 + 0.02 * layer)
        name = f"Unit{i}" if layout == "unpadded" else f"Unit{i:03d}"
        if i % 3 == 0:
            usda += _cube(name, f"{body}, {collider}", position, 4, mass=True)
            continue
        compound = i % 3 == 1
        usda += (
            f'    def Xform "{name}"'
            + (f" (\n        prepend apiSchemas = [{body}]\n    )" if compound else "")
            + "\n    {\n"
            + ("        float physics:mass = 1.0\n" if compound else "")
            + f"        double3 xformOp:translate = ({position[0]}, {position[1]}, {position[2]})\n"
            '        uniform token[] xformOpOrder = ["xformOp:translate"]\n\n'
        )
        if compound:
            for index, offset in enumerate(((0, 0, 0), (0.15, 0.05, 0), (0, 0.05, 0.15))):
                usda += _cube(f"collider{index}", collider, offset, 8)
        else:
            usda += _cube("base", f"{body}, {collider}", (0, 0, 0), 8, mass=True)
            usda += _cube("link", f"{body}, {collider}", (0.22, 0, 0), 8, mass=True)
            usda += (
                '        def PhysicsRevoluteJoint "joint"\n        {\n'
                f"            rel physics:body0 = </World/{name}/base>\n"
                f"            rel physics:body1 = </World/{name}/link>\n"
                '            uniform token physics:axis = "Z"\n'
                "            point3f physics:localPos0 = (0.11, 0, 0)\n"
                "            point3f physics:localPos1 = (-0.11, 0, 0)\n"
                "            quatf physics:localRot0 = (1, 0, 0, 0)\n"
                "            quatf physics:localRot1 = (1, 0, 0, 0)\n"
                "        }\n\n"
            )
        usda += "    }\n\n"
    return usda + "}\n"


def _simulate(tmp_path, usd_path, tag: str, rendering: bool):
    """Loads and steps the stage in a fresh process; returns [path, position bits] in read order."""
    result_path = tmp_path / f"positions_{tag}.json"
    result = subprocess.run(
        [sys.executable, "-c", _CHILD_SCRIPT, str(usd_path), str(result_path), "1" if rendering else "0"],
        check=False,
        capture_output=True,
        text=True,
        env=os.environ.copy(),
        # Three children run per test. Together they must stay under the suite's 300 s watchdog,
        # which ends the whole session, so that a hung child fails this test with its output.
        timeout=80,
    )
    assert result.returncode == 0, f"child failed\nstdout:\n{result.stdout}\nstderr:\n{result.stderr}"
    return json.loads(result_path.read_text(encoding="utf-8"))


def _assert_same(first, second, what: str):
    order = [path for path, _ in first]
    assert order == [path for path, _ in second], f"{what}: the read API returned the bodies in another order"
    moved = [path for (path, bits), (_, other) in zip(first, second) if bits != other]
    assert not moved, f"{what}: {len(moved)} of {len(first)} bodies ended elsewhere, first {moved[0]}"


@pytest.mark.parametrize("layout", ["name_order", "scattered", "unpadded"])
def test_fresh_processes_simulate_one_stage_identically(tmp_path, layout):
    usd_path = tmp_path / "pile.usda"
    usd_path.write_text(_pile_scene(layout), encoding="utf-8")

    physics_only = _simulate(tmp_path, usd_path, "physics_only", rendering=False)
    assert len(physics_only) == 166
    with_rendering = _simulate(tmp_path, usd_path, "rendering_0", rendering=True)
    again = _simulate(tmp_path, usd_path, "rendering_1", rendering=True)
    _assert_same(with_rendering, again, "two processes with RENDERING")
    _assert_same(physics_only, with_rendering, "with RENDERING against without")
