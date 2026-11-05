#!/usr/bin/env bash
set -euo pipefail

ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
OUTPUT=${1:-"$(dirname -- "$ROOT")/hiking_deploy_g1_$(date +%Y%m%d_%H%M%S).zip"}
python3 - "$ROOT" "$OUTPUT" <<'PY'
import os
import sys
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo

root = Path(sys.argv[1])
output = Path(sys.argv[2]).expanduser().absolute()
with ZipFile(output, 'x', compression=ZIP_DEFLATED, compresslevel=1) as archive:
    for directory, folders, files in os.walk(root):
        folders[:] = [name for name in folders if name != 'recordings']
        links = [name for name in folders if (Path(directory) / name).is_symlink()]
        folders[:] = [name for name in folders if name not in links]
        for name in files + links:
            path = Path(directory) / name
            if path.absolute() != output:
                member = str(Path(root.name) / path.relative_to(root))
                if path.is_symlink():
                    info = ZipInfo(member)
                    info.create_system = 3
                    info.external_attr = path.lstat().st_mode << 16
                    archive.writestr(info, os.fsencode(os.readlink(path)))
                else:
                    archive.write(path, member)
print(output)
PY
