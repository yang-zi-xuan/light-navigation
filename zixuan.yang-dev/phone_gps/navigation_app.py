"""Identify the walking-navigation app provisioned for this LightNav deployment."""
import os
from pathlib import Path


ORIGINAL = "org.robotworkspace.phonegps"
LIGHTNAV = "org.robotworkspace.lightnavphone"


def selected():
    config = Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config")
    try:
        package = (config / "astra" / "lightnav-phone-app").read_text(encoding="ascii").strip()
    except FileNotFoundError:
        return ORIGINAL
    if package not in (LIGHTNAV, ORIGINAL):
        raise ValueError("Unknown LightNav phone application ID")
    return package


def activity(package):
    if package == ORIGINAL:
        return ORIGINAL + "/.NavigationActivity"
    if package == LIGHTNAV:
        return LIGHTNAV + "/" + ORIGINAL + ".NavigationActivity"
    raise ValueError("Unknown LightNav phone application ID")
