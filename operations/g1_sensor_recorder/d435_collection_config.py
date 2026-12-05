"""Select the sensor_hub profile for a G1 collection that skips the D435."""
import argparse
from hashlib import sha256
import os
from pathlib import Path
import sys
import tempfile

import yaml

# Use the same parser, driver predicates and recording topics as this checkout.
HUB_ROOT = Path(__file__).resolve().parents[2] / "zixuan.yang-dev/sensor_hub"
sys.path.insert(0, str(HUB_ROOT))
from sensor_hub.config import active_streams, load_yaml, validate_config
from sensor_hub.recording import STREAM_TOPICS


D435_STREAMS = {"depth_image", "realsense_color", "realsense_imu"}


def uses_d435(config):
    driver = config.get("drivers", {}).get("realsense", {})
    if not driver.get("enabled", True):
        return False
    # Launch starts the adapter by default when no stream whitelist is supplied.
    return ("streams" not in config or bool(driver.get("command") and driver.get("enabled"))
            or any(name in D435_STREAMS or spec.get("driver") == "realsense"
                   for name, spec in active_streams(config).items()))


def without_d435(config):
    config.setdefault("drivers", {}).setdefault("realsense", {})["enabled"] = False
    camera_topics = {topic for name in D435_STREAMS for topic in STREAM_TOPICS[name]}
    for name, spec in (config.get("streams") or {}).items():
        if name in D435_STREAMS or spec.get("driver") == "realsense":
            spec["enabled"] = False
            camera_topics.add(spec["input_topic"])

    recording = config.get("recording") or {}
    if recording.get("topics"):
        recording["topics"] = [topic for topic in recording["topics"] if topic not in camera_topics]
        if recording.get("enabled") and not recording["topics"]:
            print("No recording topics remain after skipping D435. Recording is disabled.", file=sys.stderr)
            recording["enabled"] = False
    validate_config(config)
    return config


def write_profile(config, directory):
    # A running or respawned node must keep reading its own immutable profile.
    data = yaml.safe_dump(config, allow_unicode=True, sort_keys=False).encode("utf-8")
    destination = directory.resolve() / ("without-d435-" + sha256(data).hexdigest() + ".yaml")
    destination.parent.mkdir(parents=True, exist_ok=True)
    if destination.is_file() and destination.read_bytes() == data:
        return destination
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(dir=destination.parent, delete=False) as stream:
            temporary = Path(stream.name)
            stream.write(data)
        os.replace(temporary, destination)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)
    return destination


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--uses-d435", action="store_true", help="print yes/no for the selected profile")
    parser.add_argument("source", type=Path)
    parser.add_argument("directory", type=Path, nargs="?", help="directory for generated profiles")
    args = parser.parse_args()
    if args.uses_d435 == bool(args.directory):
        parser.error("select --uses-d435 or supply an output directory")
    config = load_yaml(args.source)
    if args.uses_d435:
        print("yes" if uses_d435(config) else "no")
    else:
        print(write_profile(without_d435(config), args.directory))


if __name__ == "__main__":
    main()
