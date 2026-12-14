#!/usr/bin/env python3
"""Create/check SHA-256 for the distributable comparison files, excluding build/cache."""
from pathlib import Path
import argparse, hashlib, json
P=Path(__file__).resolve().parent
parser=argparse.ArgumentParser();parser.add_argument('--check',action='store_true');args=parser.parse_args()
manifest=P/'MANIFEST_SHA256.json'
if args.check:
    entries=json.loads(manifest.read_text())
    for name,digest in entries.items():
        assert hashlib.sha256((P/name).read_bytes()).hexdigest()==digest,name
    print(f'PASS: {len(entries)} published file hashes')
else:
    entries={}
    for p in sorted(P.rglob('*')):
        relative=p.relative_to(P)
        if not p.is_file() or p==manifest or any(x in relative.parts for x in ['build','generated','__pycache__']):continue
        if p.suffix in ['.aux','.out','.toc','.pyc','.log'] and relative.as_posix()!='moveit/results/run.log':continue
        entries[relative.as_posix()]=hashlib.sha256(p.read_bytes()).hexdigest()
    manifest.write_text(json.dumps(entries,indent=2)+'\n')
    print(f'Wrote {len(entries)} published file hashes')
