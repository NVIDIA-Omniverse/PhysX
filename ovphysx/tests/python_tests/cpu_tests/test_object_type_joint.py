# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

# @implements REQ-CAPI-OBJECTTYPE-001
# @covers AC-1 AC-2 AC-3 AC-4 AC-5
# @maps_to TEST-CAPI-OBJECTTYPE-001

"""Regression coverage for NVBugs 6560084.

Standalone maximal-coordinate joints must classify as ObjectType.JOINT; custom
joints as ObjectType.CUSTOM_JOINT; both distinct from INVALID (missing prim) and
from ARTICULATION_JOINT.
"""

from __future__ import annotations

import ast
from pathlib import Path
import warnings

import pytest

from ovphysx import api
from ovphysx.types import ObjectType
from test_utils import data_path, load_usd_with_ovstage


# The classification is schema-independent, so both standalone-joint scenes run
# the same checks.
@pytest.mark.parametrize(
    "usda, joint_path, body_path",
    [
        ("standalone_prismatic_joint.usda", "/World/Anchor_Slide", "/World/Slider"),
        ("revolute_joint_scene.usda", "/World/revoluteJoint", "/World/box1"),
    ],
)
def test_standalone_joint_classifies_as_joint(physx_sdk_cpu, usda, joint_path, body_path):
    load_usd_with_ovstage(physx_sdk_cpu, data_path(usda))

    assert physx_sdk_cpu.get_object_type(joint_path) == ObjectType.JOINT
    assert physx_sdk_cpu.get_object_type(body_path) == ObjectType.RIGID_BODY
    assert physx_sdk_cpu.get_object_type("/World/Does_Not_Exist") == ObjectType.INVALID


def test_articulation_joint_stays_articulation_joint(physx_sdk_cpu):
    load_usd_with_ovstage(physx_sdk_cpu, data_path("links_chain_sample.usda"))

    assert physx_sdk_cpu.get_object_type("/World/articulation/articulatedRevoluteJoint1") == (
        ObjectType.ARTICULATION_JOINT
    )


def test_object_type_joint_enum_values():
    assert int(ObjectType.JOINT) == 6
    assert int(ObjectType.CUSTOM_JOINT) == 7
    assert ObjectType.CUSTOM_JOINT != ObjectType.JOINT
    assert ObjectType.CUSTOM_JOINT != ObjectType.INVALID


def test_get_object_type_deprecation_points_at_caller(physx_sdk_cpu):
    """`_warn_legacy_api` must report the user call site, not api.py."""
    load_usd_with_ovstage(physx_sdk_cpu, data_path("revolute_joint_scene.usda"))
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always", DeprecationWarning)
        physx_sdk_cpu.get_object_type("/World/Does_Not_Exist")
    hits = [
        w
        for w in caught
        if issubclass(w.category, DeprecationWarning) and "object-type lookup is deprecated" in str(w.message)
    ]
    assert len(hits) == 1
    message = str(hits[0].message)
    assert message.startswith("ovphysx object-type lookup is deprecated")
    assert "SimObjectType" in message
    assert "PhysX.query" in message and "PhysX.read" in message
    assert "type-specific reads" in message and "not object classification" in message
    assert hits[0].filename == __file__


def test_object_type_deprecation_docs_and_stub():
    for obj in (ObjectType, api.PhysX.get_object_type):
        assert all(name in obj.__doc__ for name in ("SimObjectType", "PhysX.query", "PhysX.read"))
        assert "type-specific reads" in obj.__doc__ and "do not classify an unknown object" in obj.__doc__
    stub = ast.parse(Path(api.__file__).with_suffix(".pyi").read_text(encoding="utf-8"))
    physx = next(node for node in stub.body if isinstance(node, ast.ClassDef) and node.name == "PhysX")
    method = next(node for node in physx.body if isinstance(node, ast.FunctionDef) and node.name == "get_object_type")
    marker = next(node for node in method.decorator_list if isinstance(node, ast.Call)
                  and isinstance(node.func, ast.Name) and node.func.id == "deprecated")
    assert all(name in marker.args[0].value for name in ("SimObjectType", "PhysX.query", "PhysX.read"))
    assert "type-specific reads" in marker.args[0].value and "not object classification" in marker.args[0].value
