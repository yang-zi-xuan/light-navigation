"""Check one pass over the spatial memory's full-resolution XYZ stream."""
import argparse
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import tempfile
import time
from urllib.request import urlopen

import numpy as np

CHUNK_SLOTS = 65536
MAX_CHUNKS = 128
MAX_SLOTS = CHUNK_SLOTS * MAX_CHUNKS


def download(base, chunk):
    url = base if chunk is None else f'{base}?chunk={chunk}'
    limit = (131072 if chunk is None else CHUNK_SLOTS) * 12
    start = time.monotonic()
    with urlopen(url, timeout=4) as response:
        if response.status != 200 or response.headers.get_content_type() != 'application/octet-stream':
            raise ValueError('point stream unavailable')
        headers = response.headers
        payload = response.read(limit + 1)
    if len(payload) > limit or len(payload) % 12:
        raise ValueError('invalid point buffer length')
    xyz = np.frombuffer(payload, dtype='<f4').reshape(-1, 3)
    if not np.isfinite(xyz).all():
        raise ValueError('invalid point coordinates')
    return xyz, headers, round(1000 * (time.monotonic() - start), 2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--save-xyz', type=Path, help='save the transferred little-endian float32 XYZ triples')
    parser.add_argument('--url', default='http://127.0.0.1:18765/api/spatial-memory/points')
    parser.add_argument('--expect-full', action='store_true', help='require all 8,388,608 slots occupied')
    args = parser.parse_args()
    if args.save_xyz and args.save_xyz.exists():
        raise FileExistsError(args.save_xyz)
    preview, headers, preview_ms = download(args.url, None)
    session = headers['X-Spatial-Session']
    start = time.monotonic()
    chunks = []
    total = 1
    lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
    temporary = None
    try:
        if args.save_xyz:
            temporary = tempfile.NamedTemporaryFile(dir=args.save_xyz.parent, delete=False)
        while len(chunks) < total:
            index = len(chunks)
            xyz, h, ms = download(args.url, index)
            slots, stored = int(h['X-Spatial-Slots']), int(h['X-Spatial-Stored'])
            if (session != h['X-Spatial-Session'] or int(h['X-Spatial-Chunk']) != index
                    or not 0 <= stored <= slots <= MAX_SLOTS
                    or len(xyz) > max(0, slots - index * CHUNK_SLOTS)):
                raise ValueError(f'inconsistent metadata for chunk {index}')
            total = math.ceil(slots / CHUNK_SLOTS)
            if len(xyz):
                if temporary:
                    temporary.write(xyz.data)
                lo = np.minimum(lo, xyz.min(axis=0))
                hi = np.maximum(hi, xyz.max(axis=0))
            chunks.append(dict(chunk=index, points=len(xyz), revision=h['X-Spatial-Revision'],
                               stored=stored, latency_ms=ms))
        n = sum(r['points'] for r in chunks)
        stable_count = len({r['stored'] for r in chunks}) == 1
        static_revision = len({r['revision'] for r in chunks}) == 1
        full = n == MAX_SLOTS and len(chunks) == MAX_CHUNKS
        # Concurrent updates during the scan can move points between blocks. Exact total
        # equality is meaningful for a single revision or for an explicitly full pool.
        passed = bool(n and (not static_revision or n == chunks[0]['stored'])
                      and (not args.expect_full or full))
        if passed and temporary:
            temporary.close()
            os.link(temporary.name, args.save_xyz)
    finally:
        if temporary:
            temporary.close()
            Path(temporary.name).unlink(missing_ok=True)
    result = dict(utc=datetime.now(timezone.utc).isoformat(), session=session, passed=passed,
                  full_pool=full, preview_count=len(preview), preview_ms=preview_ms, points=n, bytes=n*12,
                  total_chunks=len(chunks), seconds=round(time.monotonic()-start, 3), stable_global_count=stable_count,
                  single_revision=static_revision, revision_first=chunks[0]['revision'], revision_last=chunks[-1]['revision'],
                  bounds_m=[lo.tolist(), hi.tolist()] if n else [], chunks=chunks)
    args.output.write_text(json.dumps(result, indent=2) + '\n')
    print({k: v for k, v in result.items() if k not in ('chunks', 'bounds_m')})
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())

