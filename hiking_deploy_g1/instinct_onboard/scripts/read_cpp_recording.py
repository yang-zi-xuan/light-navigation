"""Read and optionally replay recordings from run_d435_cpp.sh --record."""

import argparse
import struct
from collections import Counter
from pathlib import Path

import numpy as np
import yaml


def read_recording(directory):
    directory = Path(directory)
    metadata = yaml.safe_load((directory / "metadata.yaml").read_text())
    if metadata["format_version"] not in (1, 2) or metadata["byte_order"] != "little":
        raise ValueError("Unsupported recording format")
    parts = sorted(directory.glob("data_*.bin"))
    if not parts:
        raise ValueError("No recording segments found")
    for part in parts:
        with part.open("rb") as stream:
            if stream.read(8) != f"G1PKT{metadata['format_version']:03d}".encode("ascii"):
                raise ValueError(f"Invalid segment header: {part}")
            while True:
                prefix = stream.read(4)
                if not prefix:
                    break
                if len(prefix) != 4:
                    print(f"Incomplete final record in {part}; preceding records are available")
                    break
                length = struct.unpack("<I", prefix)[0]
                payload = stream.read(length)
                if len(payload) != length:
                    print(f"Incomplete final record in {part}; preceding records are available")
                    break
                yield metadata, parse_record(payload, metadata)


def parse_record(payload, metadata):
    offset = 0

    def scalar(fmt):
        nonlocal offset
        value = struct.unpack_from("<" + fmt, payload, offset)[0]
        offset += struct.calcsize("<" + fmt)
        return value

    def floats(count):
        nonlocal offset
        value = np.frombuffer(payload, dtype="<f4", count=count, offset=offset).copy()
        offset += count * 4
        return value

    row = {
        "cycle": scalar("Q"),
        "start_unix_ns": scalar("q"),
        "start_monotonic_s": scalar("d"),
        "state_age_ms": scalar("f"),
        "depth_id": scalar("Q"),
        "depth_capture_ns": scalar("q"),
        "active_policy": scalar("B"),
        "transition_target": scalar("B"),
        "phase": scalar("B"),
        "command": floats(3),
    }
    count = scalar("B")
    calls = []
    for _ in range(count):
        policy_index = scalar("B")
        call = {
            "policy": metadata["policies"][policy_index]["name"],
            "inference_ms": scalar("f"),
            "engines": {},
        }
        for engine in metadata["policies"][policy_index]["engines"]:
            call["engines"][engine["role"]] = {
                binding["name"]: floats(binding["count"]).reshape(binding["shape"])
                for binding in engine["bindings"]
            }
        calls.append(call)
    row["calls"] = calls
    row["total_ms"] = scalar("f")
    row["combined_inference_ms"] = scalar("f")
    row["depth_age_ms"] = scalar("f")
    row["blend_weight"] = scalar("f")
    row["publish_unix_ns"] = scalar("q")
    row["command_index"] = scalar("Q")
    row["target_q"] = floats(29)
    row["sent_motor_q"] = floats(29)
    if metadata["format_version"] >= 2:
        for name in ("requested_tau", "command_tau", "tau_est"):
            row[name] = floats(29)
    if offset != len(payload):
        raise ValueError(f"Unexpected bytes after cycle {row['cycle']}")
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--policy", help="Select network calls from one policy")
    parser.add_argument("--start", type=int, default=0, help="First control cycle to process")
    parser.add_argument("--count", type=int, help="Maximum selected network calls")
    parser.add_argument("--export-npz", type=Path, help="Export selected calls to a NumPy archive")
    parser.add_argument("--compare-onnx", type=Path, help="Run selected inputs through this ONNX on CPU")
    args = parser.parse_args()
    if (args.export_npz or args.compare_onnx) and not args.policy:
        parser.error("--export-npz and --compare-onnx require --policy")

    session = None
    if args.compare_onnx:
        import onnxruntime as ort

        session = ort.InferenceSession(str(args.compare_onnx), providers=["CPUExecutionProvider"])
    archives = {}
    errors = {}
    cycles = 0
    calls = Counter()
    missing = 0
    previous = None
    timings = []
    selected = 0
    for _, row in read_recording(args.directory):
        if previous is not None:
            missing += max(0, row["cycle"] - previous - 1)
        previous = row["cycle"]
        cycles += 1
        timings.append(row["total_ms"])
        for call in row["calls"]:
            calls[call["policy"]] += 1
            if row["cycle"] < args.start or (args.policy and call["policy"] != args.policy):
                continue
            if args.count is not None and selected >= args.count:
                continue
            selected += 1
            if args.export_npz:
                archives.setdefault("cycle", []).append(row["cycle"])
                archives.setdefault("inference_ms", []).append(call["inference_ms"])
                archives.setdefault("total_ms", []).append(row["total_ms"])
                archives.setdefault("depth_age_ms", []).append(row["depth_age_ms"])
                for role, bindings in call["engines"].items():
                    for name, array in bindings.items():
                        archives.setdefault(f"{role}.{name}", []).append(array)
            if session:
                bindings = call["engines"]["actor"]
                inputs = {item.name: bindings[item.name] for item in session.get_inputs()}
                outputs = session.run(None, inputs)
                for item, actual in zip(session.get_outputs(), outputs):
                    reference = bindings[item.name]
                    error = float(np.max(np.abs(actual - reference)))
                    errors[item.name] = max(errors.get(item.name, 0.0), error)
    print(f"cycles={cycles} missing_cycles={missing} calls={dict(calls)} selected_calls={selected}")
    if timings:
        print(f"total_ms_mean={np.mean(timings):.3f} p95={np.percentile(timings, 95):.3f} max={max(timings):.3f}")
    if args.export_npz:
        np.savez(args.export_npz, **{key: np.stack(values) for key, values in archives.items()})
        print(f"Saved {args.export_npz}")
    if session:
        print(f"max_absolute_onnx_difference={errors}")


if __name__ == "__main__":
    main()
