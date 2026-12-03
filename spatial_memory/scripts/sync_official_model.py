"""Copy the exact official model payload matching this checkout's manifest."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import tempfile


WORKSPACE = Path(__file__).resolve().parents[1]


def sync(source, destination, check=False):
    manifest_path = destination / 'manifest.json'
    manifest_bytes = manifest_path.read_bytes()
    if (source / 'manifest.json').read_bytes() != manifest_bytes:
        raise ValueError('Source manifest differs from the versioned manifest')
    manifest = json.loads(manifest_bytes)
    expected = {name: item['glb_sha256'] for name, item in manifest['assets'].items()}
    expected[manifest['source']['urdf']] = manifest['source']['urdf_sha256']
    expected[manifest['source']['license_file']] = manifest['source']['license_sha256']
    # Validate every source before writing anything in the destination.
    for name, digest in expected.items():
        path = (source / name).resolve()
        path.relative_to(source.resolve())
        if hashlib.sha256(path.read_bytes()).hexdigest() != digest:
            raise ValueError('Source model hash differs: ' + name)
    backup = None
    changed = []
    for name, digest in expected.items():
        target = destination / name
        if target.exists() and hashlib.sha256(target.read_bytes()).hexdigest() == digest:
            continue
        changed.append(name)
        if check:
            continue
        if target.exists():
            if backup is None:
                backup_root = WORKSPACE / '.runtime/model-backups'
                backup_root.mkdir(parents=True, exist_ok=True)
                backup = Path(tempfile.mkdtemp(prefix='before-sync-', dir=str(backup_root)))
            saved = backup / name
            saved.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(target, saved)
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source / name, target)
    return dict(verified_source_files=len(expected)+1, payload_changes=len(changed),
                check_only=check, backup=str(backup) if backup else None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path, help='Existing workstation src/g1_console/web/public/g1-model')
    parser.add_argument('--check', action='store_true', help='Validate and report missing/different destination files')
    args = parser.parse_args()
    destination = WORKSPACE / 'src/g1_console/web/public/g1-model'
    print(json.dumps(sync(args.source.resolve(), destination, args.check), indent=2))


if __name__ == '__main__':
    main()
