"""Pass an existing G1 capture through the standalone C++ estimator."""

import argparse
import gzip
import json
import math
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

# Matches recorder.py in docs/verification/2026-11-16/imu_static_calibration.
LOWSTATE = struct.Struct("<qqqIBB14f87f")
MOTOR_COUNT = 29
LEG_COUNT = 12


def binary_rows(path):
    with path.open("rb") as stream:
        while chunk := stream.read(LOWSTATE.size * 1024):
            if len(chunk) % LOWSTATE.size:
                raise ValueError(f"Partial lowstate record in {path}")
            for fields in LOWSTATE.iter_unpack(chunk):
                yield fields[2], fields[3], fields[4], (
                    fields[6:16]
                    + fields[20 : 20 + LEG_COUNT]
                    + fields[20 + MOTOR_COUNT : 20 + MOTOR_COUNT + LEG_COUNT]
                    + fields[20 + 2 * MOTOR_COUNT : 20 + 2 * MOTOR_COUNT + LEG_COUNT]
                )


def json_rows(path):
    loader = gzip.open if path.suffix.lower() == ".gz" else open
    with loader(path, "rt", encoding="utf-8") as stream:
        capture = json.load(stream)
    for _, _, info, sample in capture["topics"]["/lowstate"]:
        motors = sample["motors"][:LEG_COUNT]
        # The JSON capture stores q, dq, ddq, tau; ddq is unused.
        yield info["source_timestamp"], sample["tick"], sample["mode_pr"], (
            *sample["imu"][:10],
            *(motor[0] for motor in motors),
            *(motor[1] for motor in motors),
            *(motor[3] for motor in motors),
        )


def replay(executable, rows, output_path):
    count = 0
    # Read stdout after EOF so the producer and the consumer cannot block each
    # other on full pipes. Keep per-second output available for trace review.
    with tempfile.TemporaryFile(mode="w+t", encoding="utf-8") as output:
        with subprocess.Popen([str(executable.resolve())], stdin=subprocess.PIPE,
                              stdout=output, text=True, encoding="utf-8") as process:
            try:
                for stamp, tick, mode, values in rows:
                    if len(values) != 10 + 3 * LEG_COUNT:
                        raise ValueError(f"Invalid input layout at row {count + 1}")
                    # Nine significant digits preserve float32 values, so
                    # duplicate IMU samples remain duplicates on replay.
                    fields = " ".join(format(value, ".9g") for value in values)
                    process.stdin.write(f"{stamp} {tick} {mode} {fields}\n")
                    count += 1
                process.stdin.close()
            except BaseException:
                process.terminate()
                raise
            if process.wait() != 0:
                raise RuntimeError(f"Estimator replay exited with code {process.returncode}")
        output.seek(0)
        text = output.read()
    if output_path is not None:
        output_path.write_text(text, encoding="utf-8")
    records = [json.loads(line) for line in text.splitlines() if line.strip()]
    if not records or records[-1].get("summary") is not True:
        raise RuntimeError("Replay returned no terminal summary")
    summary = records[-1]
    if count == 0 or summary["sample_count"] != count:
        raise RuntimeError(f"Capture sent {count} samples, estimator read {summary['sample_count']}")
    return summary


def static_errors(summary):
    errors = []
    if summary["invalid_count"] != 0:
        errors.append("estimator reported invalid outputs")
    if summary["locked_count"] == 0 or summary["locked_segments"] == 0:
        errors.append("estimator never entered static lock")
    if summary["final_mode"] != "STATIC_LOCK":
        errors.append(f"expected STATIC_LOCK at end, got {summary['final_mode']}")
    limits = {
        "max_locked_position_excursion_m": 0.001,
        "max_locked_attitude_excursion_rad": math.radians(0.1),
        "max_position_excursion_m": 0.001,
    }
    for key, limit in limits.items():
        value = summary.get(key)
        if not isinstance(value, (int, float)) or not math.isfinite(value) or not 0 <= value < limit:
            errors.append(f"{key} = {value}, limit is {limit}")
    return errors


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", required=True, type=Path,
                        help="samples.json.gz, lowstate.bin or its recording directory")
    parser.add_argument("--executable", required=True, type=Path,
                        help="built g1_body_odom_replay executable")
    parser.add_argument("--output", type=Path, help="preserve the estimator JSON Lines trace")
    parser.add_argument("--check-static", action="store_true",
                        help="enforce V0 for an existing static capture")
    args = parser.parse_args()
    path = args.input / "lowstate.bin" if args.input.is_dir() else args.input
    rows = binary_rows(path) if path.suffix.lower() == ".bin" else json_rows(path)
    try:
        summary = replay(args.executable, rows, args.output)
    except (OSError, ValueError, KeyError, RuntimeError) as error:
        print(f"Replay failed: {error}", file=sys.stderr)
        return 1
    print(json.dumps(summary, indent=2, allow_nan=False))
    if args.check_static:
        errors = static_errors(summary)
        if errors:
            print("\n".join(errors), file=sys.stderr)
            return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
