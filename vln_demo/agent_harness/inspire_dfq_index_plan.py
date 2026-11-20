"""Plan a DFQ index move, optionally preceded by single-axis thumb clearance."""
from __future__ import annotations

from functools import lru_cache
import math

import numpy as np

from .inspire_dfq_geometry import (
    GEOMETRY,
    INDEX_PALM_CLEARANCE_UM,
    INDEX_PALM_MAX_MOTION_UM_PER_RAW,
    THUMB_PALM_CLEARANCE_UM,
)

INDEX, THUMB_BEND, THUMB_ROTATION = 3, 4, 5
_SAMPLE_STEP = 10
_THUMB_TRAVEL_PADDING = 40
_CLEARANCE_M = .0015
_INDEX_THUMB_CLEARANCE_M = .004
_ESCAPE_NOISE_M = .00015
_THUMB_LINKS = frozenset(range(1, 5))
_INDEX_LINKS = frozenset((5, 6))


def _rotations(axis, angles):
    x, y, z = axis
    cross = np.array(((0, -z, y), (z, 0, -x), (-y, x, 0)))
    return (np.eye(3) + np.sin(angles[:, None, None]) * cross
            + (1 - np.cos(angles[:, None, None])) * (cross @ cross))


class _Geometry:
    def __init__(self, side):
        links = GEOMETRY[side]
        self.joints = [None]
        self.link_boxes = []
        box_links, offsets, bases, half_lengths = [], [], [], []
        self.thumb_palm = np.array(THUMB_PALM_CLEARANCE_UM[side]) * 1e-6
        self.index_palm = np.array(INDEX_PALM_CLEARANCE_UM[side]) * 1e-6
        self.index_palm_motion = INDEX_PALM_MAX_MOTION_UM_PER_RAW[side] * 1e-6
        for i, (joint, basis, boxes) in enumerate(links):
            if joint is not None:
                parent, actuator, scale, bias, limits, xyz, rpy, axis = joint
                self.joints.append((parent, actuator, scale, bias, limits,
                                    np.array(xyz), np.array(rpy), np.array(axis)))
            # All the mesh boxes of a link share this basis. Their extrema
            # give one enclosing box in the same link frame.
            centers, halves = np.asarray(boxes).transpose(1, 0, 2)
            basis = np.asarray(basis)
            local = centers @ basis
            lo, hi = (local - halves).min(axis=0), (local + halves).max(axis=0)
            self.link_boxes.append((basis @ ((lo + hi) / 2), basis, (hi - lo) / 2))
            for center, half in boxes:
                box_links.append(i)
                offsets.append(center)
                bases.append(basis)
                half_lengths.append(half)
        self.box_links = np.array(box_links)
        self.offsets = np.array(offsets)
        self.bases = np.array(bases)
        self.half_lengths = np.array(half_lengths)
        self.radii = np.linalg.norm(self.half_lengths, axis=-1)
        self.pairs = {}
        for axis, moving in ((INDEX, _INDEX_LINKS), (THUMB_BEND, _THUMB_LINKS),
                             (THUMB_ROTATION, _THUMB_LINKS)):
            pairs = {}
            for a, link_a in enumerate(box_links):
                for b in range(a + 1, len(box_links)):
                    link_b = box_links[b]
                    if (link_a in moving) == (link_b in moving):
                        continue
                    if self.joints[link_b][0] == link_a:
                        continue
                    pairs.setdefault((link_a, link_b), []).append((a, b))
            left, right = np.array([p for group in pairs.values() for p in group]).T
            starts = np.cumsum([0] + [len(group) for group in pairs.values()])[:-1]
            self.pairs[axis] = left, right, starts, tuple(pairs)

    def link_poses(self, positions):
        # Unitree's normalized sim angles. Device units are not measured radians.
        pose = (1 - positions / 1000) * np.array((1.7, 1.7, 1.7, 1.7, .5, 1.4))
        pose[:, THUMB_ROTATION] -= .1
        rotations = [np.broadcast_to(np.eye(3), (len(pose), 3, 3))]
        translations = [np.zeros((len(pose), 3))]
        for parent, actuator, scale, bias, limits, xyz, origin, direction in self.joints[1:]:
            angles = np.clip(scale * pose[:, actuator] + bias, *limits)
            rotations.append(rotations[parent] @ origin @ _rotations(direction, angles))
            translations.append(translations[parent] + rotations[parent] @ xyz)
        return rotations, translations

    def link_face_gaps(self, poses, left, right):
        """Projected gaps between two enclosing boxes along their six face normals."""
        rotations, translations = poses
        center_a, basis_a, half_a = self.link_boxes[left]
        center_b, basis_b, half_b = self.link_boxes[right]
        delta = ((rotations[right] @ center_b + translations[right])
                 - (rotations[left] @ center_a + translations[left]))
        a = rotations[left] @ basis_a
        b = rotations[right] @ basis_b
        at, bt = a.swapaxes(1, 2), b.swapaxes(1, 2)
        alignment = np.abs(at @ b)
        gap_a = np.abs((at @ delta[..., None])[..., 0]) - half_a - alignment @ half_b
        gap_b = np.abs((bt @ delta[..., None])[..., 0]) - half_b - alignment.swapaxes(1, 2) @ half_a
        return np.maximum(gap_a.max(axis=1), gap_b.max(axis=1))

    def margins(self, positions, axis, poses=None):
        rotations, translations = self.link_poses(positions) if poses is None else poses
        rotation = np.stack(rotations, axis=1)[:, self.box_links]
        centers = (rotation @ self.offsets[..., None])[..., 0] + np.stack(
            translations, axis=1)[:, self.box_links]
        orientations = (rotation @ self.bases).swapaxes(-1, -2)
        a, b, starts, links = self.pairs[axis]
        delta = centers[:, b] - centers[:, a]
        sphere_gap = np.linalg.norm(delta, axis=-1) - self.radii[a] - self.radii[b]
        frames, near = np.nonzero(sphere_gap < _INDEX_THUMB_CLEARANCE_M)
        if near.size:
            u, v = orientations[frames, a[near]], orientations[frames, b[near]]
            cross = np.cross(u[:, :, None, :], v[:, None, :, :]).reshape(-1, 9, 3)
            directions = np.concatenate((u, v, cross), axis=-2)
            norm = np.linalg.norm(directions, axis=-1)
            unit = directions / np.where(norm > 1e-8, norm, 1)[..., None]
            center_gap = np.abs(np.einsum("...ij,...j->...i", unit, delta[frames, near]))
            radii = (np.abs(unit @ u.swapaxes(-1, -2)) @ self.half_lengths[a[near], :, None]
                     + np.abs(unit @ v.swapaxes(-1, -2)) @ self.half_lengths[b[near], :, None])[..., 0]
            sphere_gap[frames, near] = np.max(
                np.where(norm > 1e-8, center_gap - radii, -np.inf), axis=-1)
        gaps = np.minimum.reduceat(sphere_gap, starts, axis=-1)
        if (0, 2) in links:
            # The thumb joint pocket is concave. Use nearby exact mesh
            # samples here instead of filling the pocket with fitted boxes.
            cells = positions[:, (THUMB_BEND, THUMB_ROTATION)] / 40
            lo, hi = np.floor(cells).astype(int), np.ceil(cells).astype(int)
            nearby = np.stack([self.thumb_palm[a, b]
                               for a in (lo[:, 0], hi[:, 0]) for b in (lo[:, 1], hi[:, 1])])
            gaps[:, links.index((0, 2))] = nearby.min(axis=0)
        if (0, 6) in links:
            # Fitted palm boxes fill empty space next to the curled fingertip.
            # Use original mesh distances for this one-DOF pair. Each sample
            # gives a lower bound after subtracting the maximum surface travel;
            # taking the stronger bound remains conservative between samples.
            raw = positions[:, INDEX]
            lo, hi = np.floor(raw).astype(int), np.ceil(raw).astype(int)
            gaps[:, links.index((0, 6))] = np.maximum(
                self.index_palm[lo] - self.index_palm_motion * (raw - lo),
                self.index_palm[hi] - self.index_palm_motion * (hi - raw))
        return gaps


@lru_cache(maxsize=2)
def _geometry(side):
    return _Geometry(side)


def _separating(gaps):
    best = np.minimum(np.maximum.accumulate(gaps), _CLEARANCE_M)
    return np.all(gaps >= best - _ESCAPE_NOISE_M)


def finger_step_clear(side, start, axis, target):
    """Check the full single-axis sweep, with a way out of existing contact."""
    if target == start[axis]:
        return True
    geometry = _geometry(side)
    endpoint = target
    if axis in (THUMB_BEND, THUMB_ROTATION):
        # Test past the thumb target for the overrun seen during DFQ settling.
        extra = _THUMB_TRAVEL_PADDING if target > start[axis] else -_THUMB_TRAVEL_PADDING
        endpoint = min(1000, max(0, target + extra))
    count = math.ceil(abs(target - start[axis]) / _SAMPLE_STEP) + 1
    overrun = math.ceil(abs(endpoint - target) / _SAMPLE_STEP)
    samples = np.tile(np.asarray(start, dtype=float), (count + overrun, 1))
    samples[:count, axis] = np.linspace(start[axis], target, count)
    samples[count:, axis] = np.linspace(target, endpoint, overrun + 1)[1:]
    poses = geometry.link_poses(samples)
    margins = geometry.margins(samples, axis, poses)
    for column, (left, right) in enumerate(geometry.pairs[axis][3]):
        gaps = margins[:, column]
        index_thumb = axis == INDEX and (left in _THUMB_LINKS or right in _THUMB_LINKS)
        clearance = _INDEX_THUMB_CLEARANCE_M if index_thumb else _CLEARANCE_M
        if np.all(gaps >= clearance):
            continue
        # Require thumb clearance before asking the index to move.
        if index_thumb:
            return False
        if gaps[0] >= _CLEARANCE_M or gaps[count - 1] < _CLEARANCE_M:
            return False
        # An initial overlap may separate, but the sweep may not drive it
        # deeper. Once clear, subsequent samples must remain clear.
        if _separating(gaps):
            continue
        # Deepest overlap can jump between different mesh boxes on the same
        # phalanges. For thumb extension out of existing thumb/index overlap,
        # check that the enclosing links separate throughout the sweep.
        if (axis != THUMB_BEND or target <= start[axis] or gaps[0] >= 0
                or left not in _THUMB_LINKS or right not in _INDEX_LINKS):
            return False
        first_separated = np.flatnonzero(gaps >= 0)[0]
        if np.any(gaps[first_separated:] < 0):
            return False
        first_clear = np.flatnonzero(gaps >= _CLEARANCE_M)[0]
        if np.any(gaps[first_clear:] < _CLEARANCE_M - _ESCAPE_NOISE_M):
            return False
        whole = geometry.link_face_gaps(poses, left, right)
        if whole[count - 1] < _CLEARANCE_M or not _separating(whole):
            return False
    return True


def plan_index_move(side, start, target):
    """Return (axis, device target) steps, or None when no path is found."""
    index_step = (INDEX, target)
    if finger_step_clear(side, start, *index_step):
        return [index_step]
    if target <= start[INDEX]:
        # Thumb clearance is an automatic side effect only of opening.
        return None
    candidates = [
        (axis, angle)
        for axis in (THUMB_ROTATION, THUMB_BEND)
        for angle in (*range(0, 1000, 100), 1000)
        if angle != start[axis]
    ]
    candidates.sort(key=lambda step: abs(start[step[0]] - step[1]))
    first_steps = []
    for step in candidates:
        axis, angle = step
        if not finger_step_clear(side, start, axis, angle):
            continue
        cleared = list(start)
        cleared[axis] = angle
        if finger_step_clear(side, cleared, *index_step):
            return [step, index_step]
        first_steps.append((step, cleared))
    for first, cleared in first_steps:
        for second in candidates:
            axis, angle = second
            if axis == first[0] or not finger_step_clear(side, cleared, axis, angle):
                continue
            final = cleared.copy()
            final[axis] = angle
            if finger_step_clear(side, final, *index_step):
                return [first, second, index_step]
    return None
