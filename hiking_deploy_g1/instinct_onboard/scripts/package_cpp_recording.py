"""Build an offline recording viewer and ZIP the complete recording directory."""

import argparse
from pathlib import Path
import subprocess
import sys
import zipfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directories", type=Path, nargs="+", help="Completed recording directories")
    parser.add_argument("--policy", choices=["d435_student", "lsio", "lsio_unitree", "d435_unitree"], default="d435_student")
    parser.add_argument("--image-fps", type=float, default=10)
    args = parser.parse_args()
    viewer = Path(__file__).with_name("visualize_cpp_recording.py")
    for directory in args.directories:
        directory = directory.resolve()
        subprocess.run(
            [sys.executable, str(viewer), str(directory), "--policy", args.policy,
             "--image-fps", str(args.image_fps)],
            check=True,
        )
        output = directory.with_suffix(".zip")
        with zipfile.ZipFile(output, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=1) as archive:
            for path in sorted(directory.rglob("*")):
                if path.is_file():
                    archive.write(path, path.relative_to(directory.parent))
        print(f"Saved {output} ({output.stat().st_size / 1024 ** 2:.1f} MiB)", flush=True)


if __name__ == "__main__":
    main()
