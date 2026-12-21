#!/usr/bin/env bash
set -euo pipefail
ROOT=/home/ywj/git/Super-LIVO
META="$ROOT/third_party/paper_ports/_meta"
mkdir -p "$META"
for name in superlio fl2; do
  dst="$ROOT/third_party/paper_ports/$name"
  [ -d "$dst/.git" ] || continue
  git -C "$dst" rev-parse HEAD > "$META/${name}_port_head.txt"
  git -C "$dst" status --short --branch > "$META/${name}_port_status.txt"
  git -C "$dst" diff --stat > "$META/${name}_port_diff_stat.txt"
  git -C "$dst" diff --binary > "$META/${name}_paper_port.patch"
  git -C "$dst" ls-files --others --exclude-standard > "$META/${name}_port_untracked.txt"
done
for name in Super-LIO FAST-LIVO2-ROS2; do
  git -C "$ROOT/third_party/$name" status --short --branch > "$META/original_${name}_status_after.txt" || true
done
python3 - <<'PY'
import hashlib, json
from pathlib import Path
root = Path('/home/ywj/git/Super-LIVO/third_party/paper_ports')
meta = root / '_meta'
files = []
for name in ('superlio', 'fl2'):
    base = root / name
    if not base.exists():
        continue
    allowed_roots = {'src', 'include', 'config', 'launch', 'tests', 'cmake', 'scripts'}
    allowed_suffixes = {'.cpp', '.hpp', '.h', '.cc', '.c', '.py', '.sh', '.yaml', '.yml',
                        '.json', '.xml', '.txt', '.in', '.cmake'}
    for p in base.rglob('*'):
        rel = p.relative_to(base)
        if not p.is_file() or '.git' in p.parts or not rel.parts:
            continue
        if rel.parts[0] not in allowed_roots and p.name not in {'CMakeLists.txt', 'package.xml', 'build_port.sh'}:
            continue
        if p.suffix not in allowed_suffixes and p.name not in {'CMakeLists.txt', 'package.xml'}:
            continue
        if any(x in p.parts for x in ('build', 'install', 'log', 'port_build', 'port_install', 'output', 'Log', 'PCD')):
            continue
        if p.stat().st_size > 20_000_000:
            continue
        h = hashlib.sha256()
        with p.open('rb') as f:
            for block in iter(lambda: f.read(1 << 20), b''):
                h.update(block)
        files.append({'path': str(p.relative_to(root)), 'sha256': h.hexdigest(), 'bytes': p.stat().st_size})
(meta / 'source_sha256.json').write_text(json.dumps(files, indent=2) + '\n')
print(f'provenance: {len(files)} source/config files hashed')
PY
