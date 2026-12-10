#!/usr/bin/env python3
"""Check a latest-results release using only the Python standard library."""
import argparse
import hashlib
import json
from pathlib import Path


def read(p):
    return json.loads(p.read_text())


def sha(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda: f.read(1024*1024), b''):
            h.update(block)
    return h.hexdigest()


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--archive', type=Path, default=Path(__file__).resolve().parent)
    root = ap.parse_args().archive.resolve()
    known = set()
    for line in (root/'CHECKSUMS.sha256').read_text().splitlines():
        expected, name = line.split('  ', 1)
        p = Path(name)
        if p.is_absolute() or '..' in p.parts or not (root/p).resolve().is_relative_to(root):
            raise ValueError(f'Unsafe path: {name}')
        if not (root/p).is_file() or sha(root/p) != expected:
            raise ValueError(f'Checksum mismatch: {name}')
        known.add(name)
    actual = {p.relative_to(root).as_posix() for p in root.rglob('*')
              if p.is_file() and '__pycache__' not in p.parts and p.name != '.DS_Store'}
    assert actual == known | {'CHECKSUMS.sha256'}, 'Missing or unlisted archive files'
    m = read(root/'manifest.json'); assert m['current_only']
    counts = {k: len(read(root/'statistics'/f'{k}_results.json')['runs']) for k in ['static', 'dynamic', 'indoor']}
    counts['height'] = len(read(root/'statistics/height_results.json'))
    assert counts == m['counts'] == dict(static=24, dynamic=30, indoor=24, height=6)
    f = read(root/'report/figure_manifest.json')
    assert len(f['figures']) == m['figure_groups'] == 10
    assert len(list((root/'report/panels').glob('*.pdf'))) == m['independent_panels'] == 36
    assert not f.get('historical_catalog_count')
    assert not any(p.name.startswith(('11_', '12_', 'historical_', 'previous_')) for p in (root/'report').rglob('*'))
    for name, expected in read(root/'report/data_sha256.json').items():
        assert sha(root/'report'/name) == expected, name
    print(f'Verified {len(known)} files; latest 84 trials, 10 figure groups, 36 panels; no history comparison data.')


if __name__ == '__main__':
    main()
