#!/usr/bin/env python3
import json
import sys
from pathlib import Path

root = Path(sys.argv[1])
rows = []
for path in sorted(root.glob("*/summary.json")):
    data = json.loads(path.read_text())
    rows.append(data)
(root / "matrix.json").write_text(json.dumps(rows, indent=2))
def fmt(value):
    return "null" if value is None else str(value)


def node_exit(d):
    status = d.get("node_status") or {}
    if not status:
        return "not-collected"
    return ", ".join(f"{name}:{info['exit']}" for name, info in status.items())


lines = ["# C split group matrix", "",
         "| group | rc | node exit | body | inject | LIO frames | VIO | C pub | host applied | stale |",
         "|---|---:|---|---|---:|---:|---:|---:|---:|---:|"]
for d in rows:
    c = d["counts"]
    lines.append("| {group} | {rc} | {node} | {body} | {inject} | {lio} | {vio} | {pub} | {app} | {stale} |".format(
        group=d["group"], rc=d["returncode"], node=node_exit(d), body=d["body_frame"],
        inject=d["inject"], lio=fmt(c["lio_last_frame"]), vio=fmt(c["vio_processed"]),
        pub=fmt(c["c_published"]), app=fmt(c["host_applied"]), stale=fmt(c["host_stale"])))
lines += ["", "Null/missing counters are not zero. See each summary.json for map/timing semantics. "
              "No accuracy ranking is implied by this table.", ""]
(root / "matrix.md").write_text("\n".join(lines))
print("\n".join(lines))
