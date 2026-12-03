"""Compare unlabelled coverage reserve policies against the archived G1 149-frame recording.

Build the normal test_memory executable first. Run:
  python replay_reserve.py --test-exe /path/to/test_memory --input registered.npz --out comparison.json
The intermediate file holds little-endian int64 source times, double base XYZ, and float32
measurements. No pre-cropping, sorting, voxelisation, or deduplication is applied in Python.
"""

import argparse
import hashlib
import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile

import numpy as np


EXPECTED_SHA256 = "9825bc67adedfbd232283681861d936f89c91f6a4fddff79d609cb965b20ef79"


def convert(recording, binary):
    if hashlib.sha256(recording.read_bytes()).hexdigest() != EXPECTED_SHA256:
        raise ValueError("Input does not match the archived 149-frame G1 recording")
    with np.load(recording, allow_pickle=False) as archive, binary.open("wb") as output:
        stamps = archive["stamp_ns"]
        bases = archive["base_xyz"]
        offsets = archive["offsets"]
        xyz = archive["xyz"]
        if (len(stamps) != 149 or bases.shape != (len(stamps), 3)
                or len(offsets) != len(stamps) + 1 or offsets[0] != 0 or offsets[-1] != len(xyz)
                or np.any(np.diff(stamps) <= 0) or np.any(np.diff(offsets) < 0)
                or xyz.shape[1:] != (3,)):
            raise ValueError("Unexpected recording dimensions or time order")
        output.write(struct.pack("<I", len(stamps)))
        for i, stamp in enumerate(stamps):
            frame = xyz[offsets[i]:offsets[i + 1]]
            output.write(struct.pack("<q3dI", stamp, *bases[i], len(frame)))
            output.write(np.asarray(frame, dtype="<f4").tobytes(order="C"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--test-exe", type=Path, required=True)
    parser.add_argument("--input", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if sys.byteorder != "little":
        raise ValueError("The C++ replay reader requires a little-endian host")
    runs = []
    with tempfile.TemporaryDirectory() as tmp:
        binary = Path(tmp, "g1-points.bin")
        convert(args.input, binary)
        for capacity in (524288, 4194304):
            for reserve in (0.0, 0.125):
                process = subprocess.run([str(args.test_exe.resolve()), "--replay-bin",
                                          str(binary), str(capacity), str(reserve)],
                                         capture_output=True, text=True)
                if process.returncode:
                    raise RuntimeError(process.stderr or process.stdout)
                runs.append(json.loads(process.stdout))
    baseline, constrained, large_before, large_after = runs
    if constrained["covered_cm_buckets"] <= baseline["covered_cm_buckets"]:
        raise AssertionError("No new-bucket coverage gained under small-pool pressure")
    if large_before["covered_cm_buckets"] != large_after["covered_cm_buckets"] or large_after["reserve_rejected"]:
        raise AssertionError("Reserve affected the unsaturated larger pool")
    result = {
        "recording": args.input.name,
        "sha256": EXPECTED_SHA256,
        "method": "C++ Memory with registered map XYZ and each frame's paired base XYZ and original nanosecond stamp. No surface labels or ray evidence. Frame numbers start at 1; zero means the event did not occur.",
        "runs": runs,
        "small_pool_additional_covered_cm_buckets": constrained["covered_cm_buckets"] - baseline["covered_cm_buckets"],
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
