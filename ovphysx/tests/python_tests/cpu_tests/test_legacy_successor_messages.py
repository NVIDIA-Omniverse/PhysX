# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

# @implements REQ-CAPI-CONTACT-003
# @covers AC-4
# @implements REQ-CAPI-OBJECTTYPE-001
# @covers AC-5
# @implements REQ-CAPI-SDF-001
# @covers AC-3
# @maps_to TEST-CAPI-CONTACT-003 TEST-CAPI-OBJECTTYPE-001 TEST-CAPI-SDF-001

"""Pin the successor guidance attached to each legacy C declaration."""

import re
from pathlib import Path


def test_legacy_c_successor_messages():
    header = (Path(__file__).resolve().parents[3] / "include/ovphysx/ovphysx_legacy.h").read_text(encoding="utf-8")
    # Key by function, not message: a family shares text except the filter-path getter.
    declarations = {name: message for message, name in re.findall(
        r'OVPHYSX_DEPRECATED_MSG\(\s*"([^"\n]*)"\s*\)\s*'
        r'ovphysx_result_t\s+(ovphysx_\w+)\s*\(', header
    )}
    contacts = (
        "ovphysx_create_contact_binding", "ovphysx_destroy_contact_binding",
        "ovphysx_get_contact_binding_spec", "ovphysx_contact_binding_get_sensor_paths",
        "ovphysx_contact_binding_get_filter_paths", "ovphysx_get_contact_binding_capacity",
        "ovphysx_read_contact_net_normal_forces", "ovphysx_read_contact_net_friction_forces",
        "ovphysx_read_contact_normal_force_matrix", "ovphysx_read_contact_friction_force_matrix",
        "ovphysx_read_normal_contact_data", "ovphysx_read_friction_contact_data",
        "ovphysx_read_raw_contact_data", "ovphysx_contact_binding_get_other_actor_paths_from_ids",
    )
    sdfs = ("ovphysx_create_sdf_view", "ovphysx_sdf_view_get_count",
            "ovphysx_sdf_view_get_max_query_points", "ovphysx_evaluate_sdf", "ovphysx_destroy_sdf_view")
    for name in contacts:
        assert declarations[name].startswith("ovphysx contact bindings are deprecated"), name
        assert re.search(r"\bovphysx_query\b", declarations[name]), name
        assert all(part in declarations[name] for part in (
            "ovphysx_query_contacts", "ovphysx_read", "OVPHYSX_QUERY_TARGET_CONTACT_SENSOR")), name
    filter_paths = declarations["ovphysx_contact_binding_get_filter_paths"]
    assert "resolved filter-path lookup has no direct successor" in filter_paths
    for name in contacts:
        if name != "ovphysx_contact_binding_get_filter_paths":
            assert "no direct successor" not in declarations[name], name
    for name in sdfs:
        assert declarations[name].startswith("ovphysx SDF views are deprecated"), name
        assert all(part in declarations[name] for part in (
            "ovphysx_evaluate_sdf_shapes", "OVPHYSX_QUERY_TARGET_SDF_SHAPE")), name
    assert all(part in declarations["ovphysx_get_object_type"] for part in (
        "ovphysx_get_object_type is deprecated", "ovphysx_query_target_t", "ovphysx_query", "ovphysx_read",
        "type-specific reads", "not an object classification API"))


def test_sdf_python_stub_successor_message():
    import ast

    stub = (Path(__file__).resolve().parents[3] / "python/ovphysx/api.pyi").read_text(encoding="utf-8")
    module = ast.parse(stub)
    physx = next(node for node in module.body if isinstance(node, ast.ClassDef) and node.name == "PhysX")
    method = next(node for node in physx.body if isinstance(node, ast.FunctionDef) and node.name == "create_sdf_view")
    marker = next(node for node in method.decorator_list if isinstance(node, ast.Call)
                  and isinstance(node.func, ast.Name) and node.func.id == "deprecated")
    assert marker.args[0].value.startswith("ovphysx SDF views are deprecated")
    assert all(part in marker.args[0].value for part in ("PhysX.evaluate_sdf_shapes", "SDF_SHAPE"))
