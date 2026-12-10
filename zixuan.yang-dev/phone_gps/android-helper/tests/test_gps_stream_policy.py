"""Execute the Android GPS publication policy on the JVM without a phone."""
from pathlib import Path
import shutil
import subprocess

import pytest


ROOT = Path(__file__).resolve().parents[1]


def test_rear_camera_compass_bearing_and_tilt(tmp_path):
    if not shutil.which("javac") or not shutil.which("java"):
        pytest.skip("JDK required for the Android compass")
    subprocess.run(["javac", "-d", str(tmp_path), str(ROOT / "src/org/robotworkspace/phonegps/RearCameraHeading.java"),
                    str(ROOT / "tests/RearCameraHeadingTest.java")], check=True, timeout=30)
    subprocess.run(["java", "-cp", str(tmp_path), "org.robotworkspace.phonegps.RearCameraHeadingTest"],
                   check=True, timeout=10)


def test_gps_fix_validity_boundaries_and_provider_failures(tmp_path):
    if not shutil.which("javac") or not shutil.which("java"):
        pytest.skip("JDK required for the Android GPS policy")
    subprocess.run([
        "javac", "-d", str(tmp_path),
        str(ROOT / "src/org/robotworkspace/phonegps/GpsStreamPolicy.java"),
        str(ROOT / "tests/GpsStreamPolicyTest.java"),
    ], check=True, capture_output=True, text=True, timeout=30)
    result = subprocess.run([
        "java", "-cp", str(tmp_path), "org.robotworkspace.phonegps.GpsStreamPolicyTest",
    ], check=True, capture_output=True, text=True, timeout=10)
    assert result.stdout.strip() == "19 GPS/location validity cases passed"


def test_walking_route_fix_quality_and_source_selection(tmp_path):
    if not shutil.which("javac") or not shutil.which("java"):
        pytest.skip("JDK required for the Android walking-route policy")
    subprocess.run([
        "javac", "-d", str(tmp_path),
        str(ROOT / "src/org/robotworkspace/phonegps/RouteFixPolicy.java"),
        str(ROOT / "src/org/robotworkspace/phonegps/GpsStreamPolicy.java"),
        str(ROOT / "tests/RouteFixPolicyTest.java"),
    ], check=True, capture_output=True, text=True, timeout=30)
    subprocess.run(["java", "-cp", str(tmp_path), "org.robotworkspace.phonegps.RouteFixPolicyTest"],
                   check=True, timeout=10)

def test_walking_route_entry_at_provider_snap(tmp_path):
    if not shutil.which("javac") or not shutil.which("java"):
        pytest.skip("JDK required for walking entry guidance")
    subprocess.run([
        "javac", "-encoding", "UTF-8", "-d", str(tmp_path),
        str(ROOT / "src/org/robotworkspace/phonegps/WalkingRouteMatch.java"),
        str(ROOT / "src/org/robotworkspace/phonegps/WalkingRouteHandoff.java"),
        str(ROOT / "tests/WalkingRouteHandoffTest.java"),
        str(ROOT / "src/org/robotworkspace/phonegps/RouteApproach.java"),
        str(ROOT / "tests/WalkingRouteMatchTest.java"),
        str(ROOT / "tests/RouteApproachTest.java"),
    ], check=True, capture_output=True, text=True, timeout=30)
    subprocess.run(["java", "-cp", str(tmp_path), "org.robotworkspace.phonegps.RouteApproachTest"],
                   check=True, timeout=10)
    subprocess.run(["java", "-cp", str(tmp_path), "org.robotworkspace.phonegps.WalkingRouteMatchTest"],
                   check=True, timeout=10)
    subprocess.run(["java", "-cp", str(tmp_path), "org.robotworkspace.phonegps.WalkingRouteHandoffTest"],
                   check=True, timeout=10)
