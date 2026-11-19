"""Independent evidence for a press: a mapped physical switch or a reversible optical response."""

import base64
import fcntl
import io
import json
import os

import numpy as np
from PIL import Image


def read_panel_switch(label):
    """Sample one configured Linux EV_KEY bit, without grabbing the device or reading keystrokes."""
    config = os.getenv("LONGAN_PANEL_SWITCH_CONFIG")
    if not config:
        return {"available": False, "reason": "no_switch_configured"}
    try:
        with open(config, encoding="utf-8") as config_file:
            mapping = json.load(config_file)
        if not isinstance(mapping, dict):
            raise ValueError("expected a map of button labels to input codes")
        if label not in mapping:
            return {"available": False, "reason": "no_switch_for_target"}
        device, code = mapping[label]["device"], mapping[label]["key_code"]
        if not isinstance(device, str) or not device.startswith("/dev/input/"):
            raise ValueError("expected a Linux input device")
        if type(code) is not int or not 0 < code <= 0x2ff:
            raise ValueError("invalid EV_KEY code")
        # linux/input.h: EVIOCGBIT(EV_KEY, len) and EVIOCGKEY(len), _IOC_READ.
        length = code // 8 + 1
        mask = 1 << (code % 8)
        with open(device, "rb", buffering=0) as input_device:
            bits = bytearray(length)
            ioctl_read = 0x80004500 | (length << 16)
            fcntl.ioctl(input_device, ioctl_read | 0x21, bits, True)
            if not bits[-1] & mask:
                return {"available": False, "reason": "key_code_unsupported"}
            fcntl.ioctl(input_device, ioctl_read | 0x18, bits, True)
            return {"available": True, "pressed": bool(bits[-1] & mask),
                    "device": device, "key_code": code}
    except (OSError, ValueError, KeyError, TypeError) as exc:
        return {"available": False, "reason": "switch_unavailable", "detail": str(exc)[:180]}


def _gray(frame):
    data = base64.b64decode(frame["jpeg_base64"], validate=True)
    with Image.open(io.BytesIO(data)) as image:
        original_size = image.size
        if original_size != (frame["jpeg_width"], frame["jpeg_height"]):
            raise ValueError("image_size_mismatch")
        image.thumbnail((800, 800), Image.Resampling.BILINEAR)
        scale = np.array(image.size) / np.array(original_size)
        return np.asarray(image.convert("L"), dtype=np.float32), scale


def _track(reference, current, point):
    """Integer-pixel normalized correlation; reject flat, ambiguous, occluded or truncated patches."""
    x, y = np.rint(point).astype(int)
    r, search = 7, 24
    h, w = reference.shape
    border = r + search
    if not (border <= x < w - border and border <= y < h - border):
        raise ValueError("feature_near_image_edge")
    template = reference[y-r:y+r+1, x-r:x+r+1]
    template = template - template.mean()
    if template.std() < 8:
        raise ValueError("feature_low_contrast")
    roi = current[y-border:y+border+1, x-border:x+border+1]
    windows = np.lib.stride_tricks.sliding_window_view(roi, template.shape)
    centered = windows - windows.mean(axis=(-2, -1), keepdims=True)
    norms = np.sqrt(np.einsum("ijkl,ijkl->ij", centered, centered)) * np.linalg.norm(template)
    scores = np.einsum("ijkl,kl->ij", centered, template) / np.maximum(norms, 1e-5)
    dy, dx = np.unravel_index(scores.argmax(), scores.shape)
    peak = scores[dy, dx]
    if peak < .86 or dx in (0, 2*search) or dy in (0, 2*search):
        raise ValueError("feature_occluded_or_out_of_range")
    scores[max(0,dy-2):dy+3, max(0,dx-2):dx+3] = -1
    if peak - scores.max() < .055:
        raise ValueError("feature_ambiguous")
    return np.array([dx-search, dy-search], dtype=float)


def panel_displacement(baseline, current, track):
    """Local mark movement relative to four rigid coplanar features, in working-image pixels."""
    reference, scale = _gray(baseline)
    after, current_scale = _gray(current)
    if after.shape != reference.shape or not np.array_equal(current_scale, scale):
        raise ValueError("image_size_mismatch")
    anchors = np.asarray(track["references_px"], dtype=float) * scale
    marker = np.asarray(track["mark_px"], dtype=float) * scale
    offsets = anchors - marker
    angles = np.sort(np.arctan2(offsets[:, 1], offsets[:, 0]))
    if np.diff(np.r_[angles, angles[0] + 2*np.pi]).max() >= np.pi:
        raise ValueError("choose_rigid_references_surrounding_mark")
    features = np.vstack((anchors, marker))
    separation = np.linalg.norm(features[:, None, :] - features[None, :, :], axis=2)
    if np.min(separation[np.triu_indices(5, 1)]) < 16:
        raise ValueError("reference_patches_overlap")
    design = np.column_stack((offsets, np.ones(4)))
    if np.linalg.cond(offsets) > 10:
        raise ValueError("poor_reference_geometry")
    shifts = np.stack([_track(reference, after, p) for p in anchors])
    affine, _, rank, _ = np.linalg.lstsq(design, shifts, rcond=None)
    residual = float(np.linalg.norm(design @ affine - shifts, axis=1).max())
    if rank < 3 or residual > 1.25:
        raise ValueError("reference_plane_inconsistent")
    delta = _track(reference, after, marker) - affine[2]
    return {"residual_px": delta.tolist(), "reference_error_px": residual,
            "scale_from_source": scale.tolist()}
