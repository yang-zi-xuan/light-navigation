"""Check the real G1 collection profiles without starting any ROS processes."""
import copy
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import d435_collection_config as profiles
from sensor_hub.config import active_streams, load_yaml
from sensor_hub.recording import required_streams


class D435CollectionConfigTests(unittest.TestCase):
    def test_g1_profiles_preserve_other_streams_drivers_recording_and_qos(self):
        for basename in ("sensors_g1_15.yaml", "sensors_g1_15_navigation.yaml"):
            with self.subTest(profile=basename), tempfile.TemporaryDirectory() as directory:
                source = profiles.HUB_ROOT / "config" / basename
                config = load_yaml(source)
                self.assertTrue(profiles.uses_d435(config))
                self.assertIn("depth_image", active_streams(config))
                self.assertEqual("depth_image" in required_streams(config), basename == "sensors_g1_15.yaml")
                program = [sys.executable, profiles.__file__]
                path = Path(subprocess.check_output(program + [str(source), directory], text=True).strip())
                self.assertEqual(path.parent, Path(directory))
                derived = load_yaml(path)
                self.assertFalse(derived["drivers"]["realsense"]["enabled"])
                self.assertEqual(subprocess.check_output(program + ["--uses-d435", str(path)], text=True).strip(), "no")
                self.assertEqual(set(required_streams(derived)), set(required_streams(config)) - profiles.D435_STREAMS)
                self.assertEqual(active_streams(derived),
                                 {k: v for k, v in active_streams(config).items() if k not in profiles.D435_STREAMS})
                self.assertEqual({k: v for k, v in derived.items() if k not in ("drivers", "streams", "recording")},
                                 {k: v for k, v in config.items() if k not in ("drivers", "streams", "recording")})
                for driver, spec in config["drivers"].items():
                    if driver != "realsense":
                        self.assertEqual(derived["drivers"][driver], spec)
                camera_topics = {config["streams"][k]["input_topic"] for k in profiles.D435_STREAMS}
                recording = dict(config["recording"])
                recording["topics"] = [topic for topic in recording["topics"] if topic not in camera_topics]
                self.assertEqual(derived["recording"], recording)
                self.assertEqual(profiles.write_profile(derived, Path(directory)), path)

    def test_enabled_recorder_keeps_custom_topics_and_drops_camera_auxiliary(self):
        config = load_yaml(profiles.HUB_ROOT / "config/sensors_g1_15.yaml")
        config["recording"].update(enabled=True, topics=["/other/topic", "/sensors/realsense/status"])
        derived = profiles.without_d435(copy.deepcopy(config))
        self.assertTrue(derived["recording"]["enabled"])
        self.assertEqual(derived["recording"]["topics"], ["/other/topic"])
        config["recording"]["topics"] = ["/sensors/realsense/status"]
        self.assertFalse(profiles.without_d435(config)["recording"]["enabled"])


if __name__ == "__main__":
    unittest.main()
