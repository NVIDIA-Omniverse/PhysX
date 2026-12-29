# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Detect the first sampled normal force between a falling sphere and a supported box."""
import math

import ovstage
from ovphysx import PhysX, PhysXConfig
from ovphysx.population import physics_population_descs
from ovphysx.samples.python_samples.schema_support import physx_schema_paths
from ovphysx.types import ContactSelection, SimObjectType

SCENE = """#usda 1.0
(
    metersPerUnit = 1
    kilogramsPerUnit = 1
    upAxis = "Z"
)

def Xform "World"
{
    def PhysicsScene "PhysicsScene" (
        prepend apiSchemas = ["PhysxSceneAPI"]
    )
    {
        bool physxScene:disableSleeping = 1
    }

    def Cube "Plate" (
        prepend apiSchemas = ["PhysicsCollisionAPI"]
    )
    {
        double size = 1
        double3 xformOp:translate = (0, 0, -0.05)
        float3 xformOp:scale = (2, 2, 0.1)
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
    }

    def Cube "Box" (
        prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI",
                              "PhysicsMassAPI", "PhysxContactReportAPI"]
    )
    {
        double size = 0.5
        float physics:mass = 2
        float physxContactReport:threshold = 0
        double3 xformOp:translate = (0, 0, 0.25)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
    def Sphere "Sphere" (
        prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI", "PhysicsMassAPI"]
    )
    {
        double radius = 0.15
        float physics:mass = 1
        double3 xformOp:translate = (0, 0, 1.5)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
}
"""

BOX = "/World/Box"
SPHERE = "/World/Sphere"
PLATE = "/World/Plate"
DT = 1 / 120
EPSILON_N = 0.01


def read_cuda_row(sim, paths, kind, attribute, row, **selection):
    with sim.read_sync(kind, [attribute], **selection) as result:
        for group in result.groups:
            names = paths.get_path_strings(group.prim_list)
            if row in names:
                tensor = group.tensors[0]
                if not tensor.device.is_cuda:
                    raise RuntimeError(f"{attribute} is on {tensor.device}. Check DirectGPU settings.")
                return tensor.numpy()[names.index(row)].copy(), str(tensor.device)
    raise RuntimeError(f"No {attribute} row for {row}. Check paths, schema registration and warmup.")


def detect_first_impact(sim, stage):
    paths = ovstage.PathDictionary(stage)
    # Each filter contributes three world-space force components in list order.
    contacts = [ContactSelection(BOX, [SPHERE, PLATE])]
    for step in range(1, 241):
        sim.step_sync(DT)
        pos, pose_device = read_cuda_row(sim, paths, SimObjectType.RIGID_BODY, "position", SPHERE, pattern=SPHERE)
        forces, force_device = read_cuda_row(
            sim, paths, SimObjectType.CONTACT_SENSOR, "normalContactForceMatrix", BOX, contacts=contacts
        )
        sphere_force = math.hypot(*forces[:3])
        support_z = float(forces[5])
        sphere_z = float(pos[2])
        if not all(map(math.isfinite, (sphere_z, sphere_force, support_z))):
            raise ValueError("Nonfinite position or force")
        if step == 1:
            initial_z = sphere_z
            if sphere_force > EPSILON_N:
                raise ValueError("Expected a separated pair on the first step")
            if support_z <= EPSILON_N:
                raise ValueError("Expected the plate to support the box on the first step")
            print(f"Position {SPHERE} on {pose_device}. Sensor {BOX} on {force_device}. Filters {SPHERE}, {PLATE}.")
            print(f"Initial step {step}, t={step * DT:.4f} s: sphere z={initial_z:.4f} m, "
                  f"sphere-box |F|={sphere_force:.4f} N, plate-on-box Fz={support_z:.4f} N.")
        elif sphere_force > EPSILON_N:
            drop = initial_z - sphere_z
            if drop <= 0.1:
                raise ValueError("Expected the sphere to move down by at least 0.1 m")
            print(f"First sampled impact at step {step}, t={step * DT:.4f} s: sphere z={sphere_z:.4f} m "
                  f"(drop {drop:.4f} m), sphere-box |F|={sphere_force:.3f} N, plate-on-box Fz={support_z:.3f} N.")
            return
    raise RuntimeError("No sampled impact in 2 s. Check filter, geometry, timestep and reporting.")


def main():
    ovstage.population.register_usd_schemas([str(p) for p in physx_schema_paths()])
    stage = ovstage.Stage("pair_impact")
    try:
        ovstage.population.open_usd_from_string_with_desc(
            stage, SCENE, ordinal=1, time=ovstage.population.DEFAULT_TIME,
            descs=physics_population_descs(rendering=True),
        )
        stage.advance_write_floor(ordinal=1).wait()
        sim = PhysX(config=PhysXConfig(carbonite_overrides={"/physics/suppressReadback": True}))
        try:
            sim.wait_task(sim.attach_ovstage(stage, read_ordinal=1))
            try:
                detect_first_impact(sim, stage)
            finally:
                sim.wait_task(sim.detach_ovstage())
        finally:
            sim.destroy()
    finally:
        stage.destroy()


if __name__ == "__main__":
    main()
