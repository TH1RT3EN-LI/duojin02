# File:        scan_contract.py
# Description: Check that maps and incoming scans use compatible geometry and timing.
#
# Author:      litianshun
# Email:       litianshun.cn@gmail.com
# Copyright:   Copyright (c) 2026 litianshun
#
# All rights reserved.

"""Fail closed when map and query use different scan geometry/time conventions."""

import json
import math
from pathlib import Path

SCHEMA = "duojin02.scan_geometry.v2"
MEASUREMENT_CONTRACT = {
    "measurement_geometry_version": "typed-rays.v2",
    "sensor_no_return_policy": "max-or-positive-infinity",
    "capture_time_evidence_status": "uncalibrated",
    "beam_order_evidence_status": "original-index-increasing-time-assumed",
}
DEFAULTS = {
    "scan_motion_compensation": False,
    "capture_time_offset_sec": 0.0,
    "capture_time_mapping_id": "header-first-ray-assumed-v1",
    "capture_time_mapping_source": "",
    "scan_reference_fraction": 0.0,
    "scan_max_tf_gap_sec": 0.1,
}


def motion_model(parameters):
    """Describe the implemented conditional model, without certifying TF noise."""
    return {
        "version": "conditional-trajectory.v1",
        "trajectory": (
            "se2_interpolated"
            if parameters.get("scan_motion_compensation", False)
            else "rigid_at_reference"
        ),
        "provider": "tf_pose_history",
        "temporal_covariance": "not_supplied",
        "uncertainty": "conditional_not_marginalized",
        "evidence_independence": "unknown",
        "shared_motion": "conditioned_not_marginalized",
        "beam_noise_model": "consumer_defined",
    }


def contract(parameters):
    result = {
        "schema": SCHEMA,
        **MEASUREMENT_CONTRACT,
        **{key: parameters.get(key, value) for key, value in DEFAULTS.items()},
    }
    if type(result["scan_motion_compensation"]) is not bool:
        raise ValueError("scan_motion_compensation must be a YAML boolean")
    result["motion_model"] = motion_model(result)
    if "motion_model" in parameters and parameters["motion_model"] != result["motion_model"]:
        raise ValueError(
            "unsupported motion_model; only conditional deterministic trajectories are implemented"
        )
    for key in ("capture_time_offset_sec", "scan_reference_fraction", "scan_max_tf_gap_sec"):
        value = result[key]
        if type(value) not in (int, float) or not math.isfinite(value):
            raise ValueError(f"{key} must be finite")
    if not 0 <= result["scan_reference_fraction"] <= 1 or result["scan_max_tf_gap_sec"] <= 0:
        raise ValueError("invalid scan reference fraction or TF gap")
    if (
        not isinstance(result["capture_time_mapping_id"], str)
        or not result["capture_time_mapping_id"]
    ):
        raise ValueError("capture_time_mapping_id must be nonempty")
    if not isinstance(result["capture_time_mapping_source"], str):
        raise ValueError("capture_time_mapping_source must be text")
    if result["capture_time_offset_sec"] != 0 and (
        result["capture_time_mapping_id"] == DEFAULTS["capture_time_mapping_id"]
        or not result["capture_time_mapping_source"].strip()
    ):
        raise ValueError("nonzero capture offset requires explicit mapping ID and evidence source")
    return result


def _uses_default_geometry(value):
    return all(value.get(key) == DEFAULTS[key] for key in DEFAULTS if key != "scan_max_tf_gap_sec")


def validate_map_contract(map_yaml, parameters):
    """Require the current contract whenever the map declares one."""
    expected = contract(parameters)
    path = Path(map_yaml).expanduser().resolve()
    bundled = (path.parent / "snapshot.json").is_file()
    sidecar = (
        path.parent / "scan_geometry.json" if bundled else path.with_suffix(".scan_geometry.json")
    )
    if not sidecar.is_file():
        if not bundled and _uses_default_geometry(expected):
            return
        raise ValueError(
            f"Map lacks its scan geometry contract: {sidecar}. Rebuild the map with the same "
            "time mapping and scan_motion_compensation setting before localization."
        )
    actual = json.loads(sidecar.read_text())
    if actual != expected:
        raise ValueError(
            f"Map/query scan geometry contracts differ: {sidecar}. Select matching mapping "
            "and localization parameters or rebuild the map."
        )
    # Equality treats false as 0 and true as 1. Also check the declared field types.
    contract(actual)
