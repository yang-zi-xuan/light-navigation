"""Camera-independent target fields for Pocket gimbal commands."""

import math


VIEW_FIELDS = ("pan_deg", "pan_delta_deg", "tilt_deg", "tilt_delta_deg", "zoom_ratio")
RELATIVE_VIEW_FIELDS = {"pan_delta_deg": "pan_deg", "tilt_delta_deg": "tilt_deg"}


def finite_number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    try:
        result = float(value)
    except OverflowError:
        return None
    return result if math.isfinite(result) else None


def valid_targets(targets):
    return (bool(targets) and not targets.keys() - VIEW_FIELDS
            and not any(relative in targets and absolute in targets
                        for relative, absolute in RELATIVE_VIEW_FIELDS.items())
            and all(finite_number(value) is not None for value in targets.values()))
